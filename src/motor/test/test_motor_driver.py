import sys
import types

import pytest
from std_msgs.msg import Bool, Float64


class FakeGPIO(types.ModuleType):
    """Records pin levels and PWM duty cycles instead of touching hardware."""
    BOARD, OUT = "BOARD", "OUT"
    LOW, HIGH = False, True

    def __init__(self):
        super().__init__("RPi.GPIO")
        self.levels = {}
        self.pwms = {}

    def setwarnings(self, _):
        pass

    def setmode(self, _):
        pass

    def setup(self, pin, _mode, initial=False):
        self.levels[pin] = bool(initial)

    def output(self, pin, value):
        self.levels[pin] = bool(value)
        assert not (self.levels.get(15) and self.levels.get(13)), "left F and R both high"
        assert not (self.levels.get(16) and self.levels.get(18)), "right F and R both high"

    def PWM(self, pin, frequency):
        gpio = self

        class Pwm:
            def __init__(self):
                gpio.pwms[pin] = None

            def start(self, duty):
                gpio.pwms[pin] = duty

            def ChangeDutyCycle(self, duty):
                gpio.pwms[pin] = duty

            def stop(self):
                gpio.pwms[pin] = None

        return Pwm()

    def cleanup(self):
        pass


@pytest.fixture
def driver(monkeypatch):
    gpio = FakeGPIO()
    rpi = types.ModuleType("RPi")
    rpi.GPIO = gpio
    monkeypatch.setitem(sys.modules, "RPi", rpi)
    monkeypatch.setitem(sys.modules, "RPi.GPIO", gpio)
    monkeypatch.delitem(sys.modules, "motor.motor_driver", raising=False)

    import importlib

    import rclpy
    motor_driver = importlib.import_module("motor.motor_driver")  # fresh, bound to this fake

    clock = [100.0]
    monkeypatch.setattr(motor_driver.time, "monotonic", lambda: clock[0])
    rclpy.init()
    node = motor_driver.MotorDriver()
    node.gpio, node.clock = gpio, clock
    yield node
    node.destroy_node()
    rclpy.shutdown()


def command(node, side, pwm=None, enable=None):
    callbacks = {s.topic_name: s.callback for s in node.subscriptions}
    if enable is not None:
        callbacks[f"/motor/en_{side}"](Bool(data=enable))
    if pwm is not None:
        callbacks[f"/motor/pwm_{side}"](Float64(data=pwm))
    node._update()


def test_wheel_output(driver):
    from motor.motor_driver import wheel_output
    assert wheel_output(50.0, True, 100.0) == (50.0, True, False)
    assert wheel_output(-50.0, True, 100.0) == (50.0, False, True)
    assert wheel_output(-50.0, True, 100.0, invert=True) == (50.0, True, False)
    assert wheel_output(150.0, True, 80.0) == (80.0, True, False)
    assert wheel_output(50.0, False, 100.0) == (0.0, False, False)
    assert wheel_output(0.0, True, 100.0) == (0.0, False, False)


def test_starts_stopped_and_disabled(driver):
    driver._update()
    assert driver.gpio.pwms == {11: 0.0, 22: 0.0}
    assert not any(driver.gpio.levels[p] for p in (15, 13, 16, 18))


def test_pwm_ignored_while_disabled(driver):
    command(driver, "left", pwm=50.0)
    assert driver.gpio.pwms[11] == 0.0
    assert not driver.gpio.levels[15]


def test_forward_and_backward(driver):
    command(driver, "left", enable=True, pwm=60.0)
    assert driver.gpio.pwms[11] == 60.0
    assert driver.gpio.levels[15] and not driver.gpio.levels[13]

    command(driver, "right", enable=True, pwm=-30.0)
    assert driver.gpio.pwms[22] == 30.0
    assert driver.gpio.levels[18] and not driver.gpio.levels[16]

    command(driver, "left", pwm=-40.0)  # reverse direction without passing through both high
    assert driver.gpio.pwms[11] == 40.0
    assert driver.gpio.levels[13] and not driver.gpio.levels[15]


def test_clamped_to_max_pwm(driver):
    command(driver, "left", enable=True, pwm=250.0)
    assert driver.gpio.pwms[11] == 100.0


def test_disable_stops(driver):
    command(driver, "right", enable=True, pwm=80.0)
    command(driver, "right", enable=False)
    assert driver.gpio.pwms[22] == 0.0
    assert not driver.gpio.levels[16] and not driver.gpio.levels[18]


def test_watchdog_stops_without_commands(driver):
    command(driver, "left", enable=True, pwm=50.0)
    driver.clock[0] += 0.4
    driver._update()
    assert driver.gpio.pwms[11] == 50.0
    driver.clock[0] += 0.2  # 0.6 s since the last command > command_timeout (0.5 s)
    driver._update()
    assert driver.gpio.pwms[11] == 0.0
    assert not driver.gpio.levels[15]


def test_zero_command_applies_immediately(driver):
    command(driver, "left", enable=True, pwm=70.0)
    assert driver.gpio.pwms[11] == 70.0
    callbacks = {s.topic_name: s.callback for s in driver.subscriptions}
    callbacks["/motor/pwm_left"](Float64(data=0.0))  # no _update() in between
    assert driver.gpio.pwms[11] == 0.0
    assert not driver.gpio.levels[15] and not driver.gpio.levels[13]


def test_disable_applies_immediately(driver):
    command(driver, "right", enable=True, pwm=50.0)
    callbacks = {s.topic_name: s.callback for s in driver.subscriptions}
    callbacks["/motor/en_right"](Bool(data=False))
    assert driver.gpio.pwms[22] == 0.0
