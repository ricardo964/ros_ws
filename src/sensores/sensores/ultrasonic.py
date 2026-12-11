"""Ultrasonic distance sensor (HC-SR04 type) on the SBC MotorShield ULTRASONIC header.

Publishes sensor_msgs/Range in meters, smoothed with a moving median filter.
No echo (nothing in range) is +inf, as REP 117 specifies.
"""

import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.experimental import EventsExecutor
from sensor_msgs.msg import Range

import RPi.GPIO as GPIO

from sensores.filters import MedianFilter

SPEED_OF_SOUND = 343.0

class Ultrasonic(Node):
    def __init__(self):
        super().__init__("ultrasonic")
        # MotorShield pins, RPi.GPIO BOARD numbering
        self.pin_trigger = self.declare_parameter("pin_trigger", 29).value
        self.pin_echo = self.declare_parameter("pin_echo", 31).value
        window = self.declare_parameter("window", 5).value
        rate_hz = self.declare_parameter("rate_hz", 30.0).value
        self.frame_id = self.declare_parameter("frame_id", "ultrasonic_link").value
        self.min_range = self.declare_parameter("min_range", 0.02).value
        self.max_range = self.declare_parameter("max_range", 4.0).value
        self.field_of_view = self.declare_parameter("field_of_view", 0.26).value  # ~15°

        # echo wait limit: round trip to max_range plus margin
        self.timeout = 2.0 * self.max_range / SPEED_OF_SOUND + 0.005
        self.filter = MedianFilter(window)
        self.publisher = self.create_publisher(Range, "ultrasonic/range", 10)

        GPIO.setwarnings(False)
        GPIO.setmode(GPIO.BOARD)
        GPIO.setup(self.pin_trigger, GPIO.OUT, initial=GPIO.LOW)
        GPIO.setup(self.pin_echo, GPIO.IN)
        time.sleep(0.1)
        self.measure()  # the first reading after power-up is often wrong: discard it

        self.timer = self.create_timer(1.0 / rate_hz, self._publish)
        self.get_logger().info(
            f"trigger pin {self.pin_trigger}, echo pin {self.pin_echo}, "
            f"median window {window}, {rate_hz} Hz")

    def measure(self) -> float:
        """One reading in meters, +inf if there is no echo."""
        GPIO.output(self.pin_trigger, True)
        time.sleep(0.00001)
        GPIO.output(self.pin_trigger, False)

        t0 = time.perf_counter()
        while GPIO.input(self.pin_echo) == 0:
            if time.perf_counter() - t0 > self.timeout:
                return math.inf
        echo_start = time.perf_counter()
        while GPIO.input(self.pin_echo) == 1:
            if time.perf_counter() - echo_start > self.timeout:
                return math.inf
        distance_m = (time.perf_counter() - echo_start) * SPEED_OF_SOUND / 2.0
        return distance_m if self.min_range <= distance_m <= self.max_range else math.inf

    def _publish(self):
        msg = Range()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.radiation_type = Range.ULTRASOUND
        msg.field_of_view = self.field_of_view
        msg.min_range = self.min_range
        msg.max_range = self.max_range
        msg.range = float(self.filter.update(self.measure()))  # meters
        self.publisher.publish(msg)

    def destroy_node(self):
        GPIO.cleanup()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = Ultrasonic()
    try:
        # EventsExecutor: ~3x less CPU than the default executor (measured with
        # base_controller under a 150 Hz IMU), which matters on the Raspberry Pi
        executor = EventsExecutor()
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
