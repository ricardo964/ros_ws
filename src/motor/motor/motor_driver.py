"""DC motor driver for the SBC MotorShield (L293D): left wheel = MOTOR1, right wheel = MOTOR2.

Subscribed topics:
  motor/pwm_left, motor/pwm_right  std_msgs/Float64  duty cycle in %, -100..100
                                   (> 0 forward, < 0 backward, 0 stop)
  motor/en_left, motor/en_right    std_msgs/Bool     enable each motor (starts disabled)

Each wheel has an enable pin (PWM = speed) and two direction pins (forward / reverse).
A control loop at rate_hz applies the last commands to the pins and stops the motors if no
pwm command arrives within command_timeout (watchdog). A 0 command (or a disable) is applied at
once in the callback, without waiting for the loop: that is how navigation_node's safety stops
reach the pins with the least latency.
"""

import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.experimental import EventsExecutor
from std_msgs.msg import Bool, Float64

import RPi.GPIO as GPIO

SIDES = ("left", "right")


def wheel_output(pwm: float, enabled: bool, max_pwm: float, invert: bool = False):
    """Command -> (duty cycle %, forward pin, reverse pin). Disabled or 0 = coast (all low)."""
    if invert:
        pwm = -pwm
    duty = min(abs(pwm), max_pwm)
    if not enabled or duty == 0.0:
        return 0.0, False, False
    return duty, pwm > 0.0, pwm < 0.0


class MotorDriver(Node):
    def __init__(self, **kwargs):
        super().__init__("motor_driver", **kwargs)
        rate_hz = self.declare_parameter("rate_hz", 150.0).value
        pwm_frequency_hz = self.declare_parameter("pwm_frequency_hz", 1000).value
        self.command_timeout = self.declare_parameter("command_timeout", 0.5).value
        self.max_pwm = self.declare_parameter("max_pwm", 100.0).value
        defaults = {"left": (11, 15, 13), "right": (22, 16, 18)}  # (en, forward, reverse)

        GPIO.setwarnings(False)
        GPIO.setmode(GPIO.BOARD)
        self.wheels = {}
        for side in SIDES:
            en, forward, reverse = defaults[side]
            pins = {
                "en": self.declare_parameter(f"pin_en_{side}", en).value,
                "forward": self.declare_parameter(f"pin_forward_{side}", forward).value,
                "reverse": self.declare_parameter(f"pin_reverse_{side}", reverse).value,
            }
            for pin in pins.values():
                GPIO.setup(pin, GPIO.OUT, initial=GPIO.LOW)
            pwm = GPIO.PWM(pins["en"], pwm_frequency_hz)
            pwm.start(0.0)
            self.wheels[side] = {
                "pins": pins,
                "pwm": pwm,
                "invert": self.declare_parameter(f"invert_{side}", False).value,
                "command": 0.0,
                "enabled": False,
                "last_command_time": None,
                "applied": None,  # last (duty, forward, reverse) written to the pins
            }
            self.create_subscription(Float64, f"motor/pwm_{side}",
                                     self._make_pwm_callback(side), 10)
            self.create_subscription(Bool, f"motor/en_{side}",
                                     self._make_enable_callback(side), 10)

        self.timer = self.create_timer(1.0 / rate_hz, self._update)
        self.get_logger().info(
            "left (MOTOR1) en/F/R = {en}/{forward}/{reverse}, ".format(**self.wheels["left"]["pins"])
            + "right (MOTOR2) en/F/R = {en}/{forward}/{reverse}, ".format(**self.wheels["right"]["pins"])
            + f"{rate_hz} Hz, PWM {pwm_frequency_hz} Hz, timeout {self.command_timeout} s "
            "(motors start disabled)")

    def _make_pwm_callback(self, side):
        def on_pwm(msg):
            wheel = self.wheels[side]
            wheel["command"] = msg.data
            wheel["last_command_time"] = time.monotonic()
            if msg.data == 0.0:
                self._apply_command(wheel)  # stops are not delayed until the next loop cycle
        return on_pwm

    def _make_enable_callback(self, side):
        def on_enable(msg):
            wheel = self.wheels[side]
            wheel["enabled"] = msg.data
            if not msg.data:
                self._apply_command(wheel)
        return on_enable

    def _update(self):
        now = time.monotonic()
        for side, wheel in self.wheels.items():
            last = wheel["last_command_time"]
            if (self.command_timeout > 0.0 and wheel["command"] != 0.0
                    and (last is None or now - last > self.command_timeout)):
                self.get_logger().warning(f"no motor/pwm_{side} for {self.command_timeout} s: stop")
                wheel["command"] = 0.0
            self._apply_command(wheel)

    def _apply_command(self, wheel):
        output = wheel_output(wheel["command"], wheel["enabled"], self.max_pwm, wheel["invert"])
        if output != wheel["applied"]:
            self._apply(wheel, output)

    @staticmethod
    def _apply(wheel, output):
        duty, forward, reverse = output
        # direction pins first low, so forward and reverse are never high at the same time
        GPIO.output(wheel["pins"]["forward"], False)
        GPIO.output(wheel["pins"]["reverse"], False)
        wheel["pwm"].ChangeDutyCycle(duty)
        GPIO.output(wheel["pins"]["forward"], forward)
        GPIO.output(wheel["pins"]["reverse"], reverse)
        wheel["applied"] = output

    def stop(self):
        for wheel in self.wheels.values():
            self._apply(wheel, (0.0, False, False))

    def destroy_node(self):
        self.stop()
        for wheel in self.wheels.values():
            wheel["pwm"].stop()
        # drop the PWM objects before cleanup: their destructor needs the GPIO chip still open
        self.wheels.clear()
        GPIO.cleanup()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MotorDriver()
    try:
        # EventsExecutor: ~3x less CPU than the default executor, which matters on the
        # Raspberry Pi
        executor = EventsExecutor()
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
