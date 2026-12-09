"""Wheel tachometers (IR slot sensors of the SBC MotorShield).

Counts the edges of IR1 (right wheel) and IR2 (left wheel) with GPIO interrupts and
publishes each wheel's angular velocity in rad/s, smoothed with an exponential low-pass.

The slot sensor cannot tell the direction of rotation: the velocity is always >= 0.
"""

import math
import threading

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float64

import RPi.GPIO as GPIO

from sensores.filters import ExponentialLowPass


class Tachometers(Node):
    def __init__(self):
        super().__init__("tachometers")
        # MotorShield pins, RPi.GPIO BOARD numbering
        pin_left = self.declare_parameter("pin_left", 12).value    # IR2
        pin_right = self.declare_parameter("pin_right", 7).value   # IR1
        slots = self.declare_parameter("slots", 20).value
        both_edges = self.declare_parameter("both_edges", True).value
        alpha = self.declare_parameter("alpha", 0.05).value
        rate_hz = self.declare_parameter("rate_hz", 150.0).value
        bouncetime_ms = self.declare_parameter("bouncetime_ms", 0).value

        # edges per wheel revolution: each slot gives a rising and a falling edge
        self.edges_per_rev = slots * (2 if both_edges else 1)
        edge = GPIO.BOTH if both_edges else GPIO.RISING

        self.lock = threading.Lock()
        self.wheels = {}
        GPIO.setwarnings(False)
        GPIO.setmode(GPIO.BOARD)
        for side, pin in (("left", pin_left), ("right", pin_right)):
            GPIO.setup(pin, GPIO.IN)
            self.wheels[side] = {
                "edge_count": 0,
                "last_count": 0,
                "filter": ExponentialLowPass(alpha),
                "publisher": self.create_publisher(Float64, f"wheel/{side}/angular_velocity", 10),
            }
            kwargs = {"bouncetime": bouncetime_ms} if bouncetime_ms > 0 else {}
            GPIO.add_event_detect(pin, edge, callback=self._make_edge_callback(side), **kwargs)

        self.last_time = self.get_clock().now()
        self.timer = self.create_timer(1.0 / rate_hz, self._publish)
        self.get_logger().info(
            f"left=IR2 pin {pin_left}, right=IR1 pin {pin_right}, "
            f"{self.edges_per_rev} edges/rev, alpha={alpha}, {rate_hz} Hz")

    def _make_edge_callback(self, side):
        def on_edge(_channel):
            with self.lock:
                self.wheels[side]["edge_count"] += 1
        return on_edge

    def _publish(self):
        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds * 1e-9
        self.last_time = now
        if dt <= 0.0:
            return
        with self.lock:
            counts = {side: wheel["edge_count"] for side, wheel in self.wheels.items()}
        for side, wheel in self.wheels.items():
            new_edges = counts[side] - wheel["last_count"]
            wheel["last_count"] = counts[side]
            angular_velocity = 2.0 * math.pi * new_edges / self.edges_per_rev / dt
            wheel["publisher"].publish(Float64(data=wheel["filter"].update(angular_velocity)))

    def destroy_node(self):
        GPIO.cleanup()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = Tachometers()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
