"""Differential-drive base controller: inverse kinematics, wheel speed PID and odometry.

This is the control layer: it turns a body velocity command into motor PWM and reports
where the robot is. It knows nothing about maps or paths (that is the navigation layer).

    cmd_vel ──► limits ──► inverse kinematics ──► (w_left, w_right) setpoints ──► PID ──► motor/pwm_*
                                                                                 ▲
    wheel/*/angular_velocity (tachometers, unsigned) ──► sign from the PWM ──────┤
                                                                                 ▼
    imu/gyro (z = yaw rate, optional) ─────────────────────────────────► odometry ──► odom + TF

Subscribed topics:
  cmd_vel                       geometry_msgs/Twist     linear.x (m/s), angular.z (rad/s)
  wheel/left/angular_velocity   std_msgs/Float64        rad/s, >= 0 (slot sensors are unsigned)
  wheel/right/angular_velocity  std_msgs/Float64        rad/s, >= 0
  imu/gyro                      geometry_msgs/Vector3Stamped  rad/s, world frame (z = yaw rate)
  control/speed_limit           std_msgs/Float64        % of the max velocities (0..100), e.g. a
                                                        safety node slowing down near obstacles

Published topics:
  motor/pwm_left, motor/pwm_right      std_msgs/Float64  duty cycle %, -100..100
  motor/en_left, motor/en_right        std_msgs/Bool     True while cmd_vel is fresh
  odom                                 nav_msgs/Odometry pose in odom_frame, twist in base_frame
  control/wheel_left/setpoint, ...     std_msgs/Float64  wheel setpoint, rad/s (for tuning)
  control/wheel_left/velocity, ...     std_msgs/Float64  signed measured wheel speed, rad/s
  TF odom_frame -> base_frame (if publish_tf)

Parameters: geometry, limits, timeouts and PID gains (LIVE_PARAMETERS) can be changed while
the node runs (`ros2 param set`, rqt_reconfigure); the rest are read-only.

Safety: the motors are disabled and stopped if cmd_vel is not received for cmd_vel_timeout
seconds, and stopped if the tachometers stop publishing for wheel_timeout seconds while
driving (otherwise the PID integral would wind up to full PWM).

Wheel direction: the tachometers cannot see the direction of rotation, so each measured speed
takes the sign of the last non-zero PWM applied to that wheel. Right after reversing, the wheel
may still spin the old way for a moment and is reported with the new sign; the PID and the
odometry tolerate that short error.
"""

import math
import time

import rclpy
from geometry_msgs.msg import TransformStamped, Twist, Vector3Stamped
from nav_msgs.msg import Odometry as OdometryMsg
from rcl_interfaces.msg import FloatingPointRange, ParameterDescriptor, SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool, Float64
from tf2_ros import TransformBroadcaster

from control.kinematics import DiffDriveKinematics, Odometry, limit_wheel_speeds, rate_limit
from control.pid import PID

SIDES = ("left", "right")

# Parameters that can be changed while the node runs:
#   name: (default, min, max, description). Defaults are only used without the YAML.
LIVE_PARAMETERS = {
    # geometry (live, so the odometry can be calibrated while driving)
    "wheel_radius": (0.03, 0.001, 1.0, "wheel radius, m (diameter 0.06 m)"),
    "wheel_separation": (0.17, 0.01, 2.0, "distance between the wheel contact points, m"),
    # limits
    "max_linear_velocity": (0.5, 0.0, 2.0, "clamp on cmd_vel linear.x, m/s"),
    "max_angular_velocity": (3.0, 0.0, 10.0, "clamp on cmd_vel angular.z, rad/s"),
    "max_wheel_speed": (20.0, 0.0, 100.0,
                        "rad/s; both wheels are scaled down together above it (0 = off)"),
    "max_wheel_acceleration": (40.0, 0.0, 1000.0, "setpoint ramp, rad/s^2 (0 = off)"),
    "max_pwm": (100.0, 0.0, 100.0, "PID output limit, %"),
    # timeouts
    "cmd_vel_timeout": (0.5, 0.0, 5.0, "s without cmd_vel -> stop and disable (0 = off)"),
    "wheel_timeout": (0.5, 0.0, 5.0, "s without tachometer data while driving -> stop (0 = off)"),
    "imu_timeout": (0.2, 0.0, 5.0, "s without imu/gyro -> heading from the wheels (0 = off)"),
    # wheel speed PID (output = PWM %)
    "pid_kf": (5.0, 0.0, 100.0, "feed-forward, % per rad/s (~ 100 / no-load wheel speed)"),
    "pid_offset": (0.0, 0.0, 100.0, "static friction / deadband compensation, %"),
    "pid_kp": (2.0, 0.0, 100.0, "proportional gain, % per rad/s"),
    "pid_ki": (10.0, 0.0, 1000.0, "integral gain, % per (rad/s * s)"),
    "pid_kd": (0.0, 0.0, 10.0, "derivative gain, % per rad/s^2"),
}

# Diagonal covariances published with the odometry (x, y, z, roll, pitch, yaw).
# z, roll and pitch are not estimated by a planar robot: a large value marks them as unknown.
POSE_COVARIANCE = (1e-3, 1e-3, 1e6, 1e6, 1e6, 1e-2)
TWIST_COVARIANCE = (1e-3, 1e-3, 1e6, 1e6, 1e6, 1e-2)


def signed_wheel_speed(speed: float, direction: float) -> float:
    """Unsigned tachometer speed -> signed speed, using the direction (+1 / -1) of the motor."""
    return math.copysign(abs(speed), direction)


def diagonal_covariance(diagonal):
    """6 diagonal values -> the row-major 6x6 covariance array used by nav_msgs/Odometry."""
    covariance = [0.0] * 36
    for i, value in enumerate(diagonal):
        covariance[i * 7] = value
    return covariance


class BaseController(Node):
    def __init__(self, **kwargs):
        super().__init__("base_controller", **kwargs)
        # Startup-only parameters (read-only: changing them needs a restart)
        rate_hz = self._declare_fixed("rate_hz", 50.0, "control and odometry loop, Hz")
        self.use_imu_heading = self._declare_fixed(
            "use_imu_heading", True, "heading change from imu/gyro z instead of the wheels")
        self.odom_frame = self._declare_fixed("odom_frame", "odom", "odometry frame")
        self.base_frame = self._declare_fixed("base_frame", "base_link", "robot frame")
        self.publish_tf = self._declare_fixed("publish_tf", True, "publish TF odom -> base")

        # Live parameters: `ros2 param set /base_controller <name> <value>` or rqt_reconfigure.
        # Each one is validated by its range and applied by _on_set_parameters.
        for name, (default, low, high, description) in LIVE_PARAMETERS.items():
            self.declare_parameter(name, default, ParameterDescriptor(
                description=description,
                floating_point_range=[FloatingPointRange(from_value=low, to_value=high)]))
        live = {name: self.get_parameter(name).value for name in LIVE_PARAMETERS}

        self.kinematics = DiffDriveKinematics(live["wheel_radius"], live["wheel_separation"])
        self.odometry = Odometry(self.kinematics)

        # latest command, as received (limits are applied in the loop, so a live change of a
        # limit affects the command already being executed)
        self.cmd_linear = 0.0
        self.cmd_angular = 0.0
        self.last_cmd_time = None
        # runtime speed limit, % of the max velocities (control/speed_limit topic)
        self.speed_limit = 100.0
        self.enabled = False
        # latest gyro yaw rate
        self.yaw_rate = 0.0
        self.last_imu_time = None

        self.wheels = {}
        for side in SIDES:
            self.wheels[side] = {
                "pid": PID(),  # gains and limits set by _apply_live_parameters
                "setpoint": 0.0,      # rate-limited wheel setpoint, rad/s
                "speed": 0.0,         # latest unsigned tachometer reading, rad/s
                "last_speed_time": None,
                "direction": 1.0,     # sign of the last non-zero PWM
                "pwm": 0.0,
                "pwm_pub": self.create_publisher(Float64, f"motor/pwm_{side}", 10),
                "en_pub": self.create_publisher(Bool, f"motor/en_{side}", 10),
                "setpoint_pub": self.create_publisher(Float64, f"control/wheel_{side}/setpoint", 10),
                "velocity_pub": self.create_publisher(Float64, f"control/wheel_{side}/velocity", 10),
            }
            self.create_subscription(Float64, f"wheel/{side}/angular_velocity",
                                     self._make_wheel_callback(side), 10)

        self.create_subscription(Twist, "cmd_vel", self._on_cmd_vel, 10)
        self.create_subscription(Float64, "control/speed_limit", self._on_speed_limit, 10)
        if self.use_imu_heading:
            self.create_subscription(Vector3Stamped, "imu/gyro", self._on_gyro, 10)
        self.odom_pub = self.create_publisher(OdometryMsg, "odom", 10)
        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None

        self.last_update_time = None
        self._apply_live_parameters(live)
        self.add_on_set_parameters_callback(self._on_set_parameters)

        self.timer = self.create_timer(1.0 / rate_hz, self._update)
        self.get_logger().info(
            f"wheel radius {live['wheel_radius']} m, separation {live['wheel_separation']} m, "
            f"{rate_hz} Hz, heading from {'IMU gyro' if self.use_imu_heading else 'wheels'}, "
            f"max {live['max_linear_velocity']} m/s {live['max_angular_velocity']} rad/s, "
            f"PID kp={live['pid_kp']} ki={live['pid_ki']} kd={live['pid_kd']} "
            f"kf={live['pid_kf']} offset={live['pid_offset']}")

    # --- parameters -----------------------------------------------------------------------

    def _declare_fixed(self, name, default, description):
        """Declare a read-only parameter (set from the YAML at startup, never at runtime)."""
        return self.declare_parameter(name, default, ParameterDescriptor(
            description=description + " (restart to change)", read_only=True)).value

    def _apply_live_parameters(self, values):
        """Apply live parameter values (a dict with any subset of LIVE_PARAMETERS)."""
        if "wheel_radius" in values or "wheel_separation" in values:
            self.kinematics = DiffDriveKinematics(
                values.get("wheel_radius", self.kinematics.wheel_radius),
                values.get("wheel_separation", self.kinematics.wheel_separation))
            self.odometry.kinematics = self.kinematics  # the pose is kept
        for name, attribute in (("max_linear_velocity", "max_linear"),
                                ("max_angular_velocity", "max_angular"),
                                ("max_wheel_speed", "max_wheel_speed"),
                                ("max_wheel_acceleration", "max_wheel_accel"),
                                ("cmd_vel_timeout", "cmd_vel_timeout"),
                                ("wheel_timeout", "wheel_timeout"),
                                ("imu_timeout", "imu_timeout")):
            if name in values:
                setattr(self, attribute, values[name])
        for wheel in self.wheels.values():
            pid = wheel["pid"]
            for gain in ("kp", "ki", "kd", "kf", "offset"):
                if f"pid_{gain}" in values:
                    setattr(pid, gain, values[f"pid_{gain}"])
            if "max_pwm" in values:
                pid.output_min, pid.output_max = -values["max_pwm"], values["max_pwm"]
                pid.integral = pid._clamp(pid.integral)

    def _on_set_parameters(self, parameters):
        """Runtime parameter change. Ranges and read-only flags are already checked by ROS
        (from the descriptors) before this runs; here the accepted values are applied."""
        values = {p.name: p.value for p in parameters if p.name in LIVE_PARAMETERS}
        self._apply_live_parameters(values)
        for name, value in values.items():
            self.get_logger().info(f"{name} = {value}")
        return SetParametersResult(successful=True)

    # --- callbacks ------------------------------------------------------------------------

    def _on_cmd_vel(self, msg: Twist):
        self.cmd_linear = msg.linear.x
        self.cmd_angular = msg.angular.z
        self.last_cmd_time = time.monotonic()

    def _on_speed_limit(self, msg: Float64):
        """Runtime speed limit in % of the max velocities, e.g. from a safety node."""
        if math.isnan(msg.data):
            return
        self.speed_limit = max(0.0, min(100.0, msg.data))
        self.get_logger().info(f"speed limit {self.speed_limit:.0f} %", throttle_duration_sec=1.0)

    def limits(self):
        """Effective (max linear m/s, max angular rad/s, max wheel rad/s): parameters x speed limit.

        A speed limit of 0 % gives zero velocities (the robot stops but stays enabled).
        """
        scale = self.speed_limit / 100.0
        return self.max_linear * scale, self.max_angular * scale, self.max_wheel_speed * scale

    def limited_command(self):
        """Last cmd_vel clamped to the effective limits: (v m/s, w rad/s)."""
        max_linear, max_angular, _ = self.limits()
        return (max(-max_linear, min(max_linear, self.cmd_linear)),
                max(-max_angular, min(max_angular, self.cmd_angular)))

    def _make_wheel_callback(self, side):
        def on_wheel_speed(msg: Float64):
            self.wheels[side]["speed"] = msg.data
            self.wheels[side]["last_speed_time"] = time.monotonic()
        return on_wheel_speed

    def _on_gyro(self, msg: Vector3Stamped):
        self.yaw_rate = msg.vector.z
        self.last_imu_time = time.monotonic()

    # --- control loop ---------------------------------------------------------------------

    @staticmethod
    def _is_fresh(last_time, now, timeout):
        return last_time is not None and (timeout <= 0.0 or now - last_time <= timeout)

    def _update(self):
        now = time.monotonic()
        dt = now - self.last_update_time if self.last_update_time is not None else 0.0
        self.last_update_time = now

        # signed wheel speeds: tachometer magnitude with the direction the motor is driven
        measured = {side: signed_wheel_speed(wheel["speed"], wheel["direction"])
                    if self._is_fresh(wheel["last_speed_time"], now, self.wheel_timeout) else 0.0
                    for side, wheel in self.wheels.items()}

        self._update_odometry(measured, dt, now)
        self._update_motors(measured, dt, now)

    def _update_motors(self, measured, dt, now):
        """cmd_vel -> wheel setpoints -> PID -> PWM, with the safety stops."""
        cmd_fresh = self._is_fresh(self.last_cmd_time, now, self.cmd_vel_timeout)
        if self.enabled and not cmd_fresh:
            self.get_logger().warning(f"no cmd_vel for {self.cmd_vel_timeout} s: motors disabled")
        self.enabled = cmd_fresh

        if cmd_fresh:
            # max_wheel_speed 0 disables the wheel limit; with a 0 % speed limit the command
            # is already (0, 0), so the wheel targets are 0 either way
            targets = limit_wheel_speeds(*self.kinematics.inverse(*self.limited_command()),
                                         self.limits()[2])
        else:
            targets = (0.0, 0.0)

        for (side, wheel), target in zip(self.wheels.items(), targets):
            if not cmd_fresh:
                wheel["setpoint"] = 0.0  # stop at once, no ramp
            else:
                wheel["setpoint"] = rate_limit(target, wheel["setpoint"], self.max_wheel_accel, dt)

            tachometer_ok = self._is_fresh(wheel["last_speed_time"], now, self.wheel_timeout)
            if wheel["setpoint"] == 0.0 or not tachometer_ok:
                if wheel["setpoint"] != 0.0:
                    self.get_logger().warning(
                        f"no wheel/{side}/angular_velocity for {self.wheel_timeout} s: stop",
                        throttle_duration_sec=1.0)
                # standing still (or blind): no PWM, and forget the integral so it cannot creep
                wheel["pid"].reset()
                wheel["pwm"] = 0.0
            else:
                wheel["pwm"] = wheel["pid"].update(wheel["setpoint"], measured[side], dt)
            if wheel["pwm"] != 0.0:
                wheel["direction"] = math.copysign(1.0, wheel["pwm"])

            # published every cycle: the motor driver has a watchdog that needs a steady stream
            wheel["pwm_pub"].publish(Float64(data=float(wheel["pwm"])))
            wheel["en_pub"].publish(Bool(data=self.enabled))
            wheel["setpoint_pub"].publish(Float64(data=float(wheel["setpoint"])))
            wheel["velocity_pub"].publish(Float64(data=float(measured[side])))

    def _update_odometry(self, measured, dt, now):
        """Integrate the pose and publish odom (+ TF)."""
        yaw_rate = None
        if self.use_imu_heading and self._is_fresh(self.last_imu_time, now, self.imu_timeout):
            yaw_rate = self.yaw_rate
        pose = self.odometry.update(measured["left"], measured["right"], dt, yaw_rate)

        stamp = self.get_clock().now().to_msg()
        qz, qw = math.sin(pose.theta / 2.0), math.cos(pose.theta / 2.0)

        msg = OdometryMsg()
        msg.header.stamp = stamp
        msg.header.frame_id = self.odom_frame
        msg.child_frame_id = self.base_frame
        msg.pose.pose.position.x = pose.x
        msg.pose.pose.position.y = pose.y
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        msg.pose.covariance = diagonal_covariance(POSE_COVARIANCE)
        msg.twist.twist.linear.x = self.odometry.linear
        msg.twist.twist.angular.z = self.odometry.angular
        msg.twist.covariance = diagonal_covariance(TWIST_COVARIANCE)
        self.odom_pub.publish(msg)

        if self.tf_broadcaster is not None:
            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id = self.odom_frame
            tf.child_frame_id = self.base_frame
            tf.transform.translation.x = pose.x
            tf.transform.translation.y = pose.y
            tf.transform.rotation.z = qz
            tf.transform.rotation.w = qw
            self.tf_broadcaster.sendTransform(tf)

    def stop(self):
        """Command zero PWM and disable both motors (used on shutdown)."""
        for wheel in self.wheels.values():
            wheel["pwm_pub"].publish(Float64(data=0.0))
            wheel["en_pub"].publish(Bool(data=False))


def main(args=None):
    rclpy.init(args=args)
    node = BaseController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.stop()
        node.destroy_node()
        rclpy.try_shutdown()
