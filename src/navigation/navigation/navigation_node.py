"""navigation_node: the only node that writes to the motors, and the owner of safety.

Subscribed:
  imu/data_raw      sensor_msgs/Imu                 base_link axes, gyro bias not removed
  ultrasonic/front  sensor_msgs/Range               front distance (remapped to ultrasonic/range)
  nav/command       robot_interfaces/NavCommand     set-point from mission_node
  nav/control       std_msgs/String                 start | start_mission | stop | pause | halt |
                                                    estop | reset
Published:
  nav/state         robot_interfaces/NavState       state_rate_hz and on every transition
  motor/pwm_left, motor/pwm_right, motor/en_left, motor/en_right   (to the motor package)

All the logic lives in NavigationCore (core.py); this file only adapts ROS messages.
"""

import math
import signal
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from robot_interfaces.msg import NavCommand, NavState
from sensor_msgs.msg import Imu, Range
from std_msgs.msg import String

from navigation.core import NavigationCore, NavStatus
from navigation.fsm import NavMode
from navigation.ros_io import TopicMotorDriver, declare_nav_params
from navigation.safety_gate import stopping_distance_m


class NavigationNode(Node):
    def __init__(self, **kwargs):
        super().__init__("navigation_node", **kwargs)
        params = declare_nav_params(self)   # raises ConfigError on unsafe values
        state_rate_hz = float(self.declare_parameter("state_rate_hz", 50.0).value)

        self.driver = TopicMotorDriver(self)
        self.core = NavigationCore(params, self.driver, self._log)
        self.state_publisher = self.create_publisher(NavState, "nav/state", 10)
        self.create_subscription(Imu, "imu/data_raw", self._on_imu, qos_profile_sensor_data)
        self.create_subscription(Range, "ultrasonic/front", self._on_range,
                                 qos_profile_sensor_data)
        self.create_subscription(NavCommand, "nav/command", self._on_command, 10)
        self.create_subscription(String, "nav/control", self._on_control, 10)

        self.last_published_mode = None
        self.last_reason = None
        self.state_period = 1.0 / state_rate_hz
        self.last_state_time = 0.0
        self.timer = self.create_timer(1.0 / params.control_rate_hz, self._on_timer)
        self.enable_timer = self.create_timer(1.0, lambda: self.driver.enable(True))
        s = params.safety
        self.get_logger().info(
            f"control {params.control_rate_hz} Hz, obstacle stop <= {s.obstacle_stop_distance_m} m "
            f"(release >= {s.obstacle_release_distance_m} m for {s.obstacle_release_time_s} s, "
            f"resume {params.obstacle_resume_mode.value}), worst-case stopping distance "
            f"{stopping_distance_m(s):.3f} m; calibrating gyro: keep the robot still")

    # --- callbacks ---------------------------------------------------------------------------

    def _log(self, level: str, message: str) -> None:
        # one call site per severity: rclpy refuses to change the severity of a call site
        logger = self.get_logger()
        if level == "error":
            logger.error(message)
        elif level == "warn":
            logger.warning(message)
        else:
            logger.info(message)

    def _on_imu(self, msg: Imu) -> None:
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        g, a = msg.angular_velocity, msg.linear_acceleration
        self.core.on_imu(stamp, (g.x, g.y, g.z), (a.x, a.y, a.z), time.monotonic())

    def _on_range(self, msg: Range) -> None:
        self.core.on_range(msg.range, msg.min_range, msg.max_range, time.monotonic())
        self._publish_if_changed()

    def _on_command(self, msg: NavCommand) -> None:
        self.core.on_command(msg.mode, msg.target_yaw_rad, msg.forward_speed, time.monotonic())

    def _on_control(self, msg: String) -> None:
        self.get_logger().info(f"control: {msg.data}")
        self.core.on_control(msg.data, time.monotonic())
        self._publish_state(self.core.status(time.monotonic()))

    def _on_timer(self) -> None:
        now = time.monotonic()
        status = self.core.control_step(now)
        if (now - self.last_state_time >= self.state_period
                or status.mode != self.last_published_mode
                or status.wait_reason != self.last_reason):
            self._publish_state(status)
        if (status.mode == NavMode.WAIT and not self.core.attitude.calibrated
                and self.core.attitude.calibrator.restarts > 0):
            self.get_logger().info("gyro calibration restarted: robot moving?",
                                   throttle_duration_sec=5.0)

    def _publish_if_changed(self) -> None:
        status = self.core.status(time.monotonic())
        if status.mode != self.last_published_mode or status.wait_reason != self.last_reason:
            self._publish_state(status)

    def _publish_state(self, status: NavStatus) -> None:
        self.last_state_time = time.monotonic()
        self.last_published_mode = status.mode
        self.last_reason = status.wait_reason
        msg = NavState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "mission"
        msg.state = int(status.mode)
        msg.yaw_rad = float(status.yaw)
        msg.yaw_rate = float(status.yaw_rate)
        msg.heading_error_rad = float(status.heading_error)
        msg.turn_done = bool(status.turn_done)
        msg.front_range_m = float(status.front_range) if math.isfinite(status.front_range) \
            else math.nan
        msg.obstacle_stop = bool(status.obstacle_stop)
        msg.ready = bool(status.ready)
        msg.wait_reason = status.wait_reason
        self.state_publisher.publish(msg)

    def stop_motors(self) -> None:
        self.core.shutdown()
        self.driver.stopped_at = None
        self.driver.stop()      # publish the 0 even if one went out a moment ago
        self.driver.enable(False)


def _raise_keyboard_interrupt(_signum, _frame):
    raise KeyboardInterrupt


def main(args=None):
    # Own SIGINT/SIGTERM handling: rclpy's handlers would shut the context down before the
    # final stop command could be published.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, _raise_keyboard_interrupt)
    signal.signal(signal.SIGTERM, _raise_keyboard_interrupt)
    node = None
    try:
        node = NavigationNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.stop_motors()
            time.sleep(0.05)   # let the middleware deliver the stop
            node.destroy_node()
        rclpy.try_shutdown()
