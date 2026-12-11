"""Differential-drive base controller without wheel encoders: open-loop wheels, gyro-closed yaw
rate and IMU-heading odometry.

This is the control layer: it turns a body velocity command into motor PWM and reports
where the robot is. It knows nothing about maps or paths (that is the navigation layer).

There is no wheel speed measurement (the tachometers are not used), so:
  - Each wheel is driven open loop: PWM = feed-forward of its speed setpoint.
  - The robot's rotation IS measured, by the IMU gyroscope: a PID on the yaw rate adds a
    correction to the commanded angular velocity. This removes the turn caused by mismatched
    motors when driving straight, and helps turning in place through the motor deadband.
  - Odometry: heading from the IMU orientation (drifts slowly: no magnetometer), position from
    the commanded linear velocity (error = the difference between commanded and real speed).

    cmd_vel ──► limits ──► ramp ──► (v, w_ref) ─┬──────────────────────────────► odometry (x, y)
                                                 │      imu/gyro z                     ▲
                                                 ▼          │                          │
                                   w_ref + yaw PID(w_ref − gyro_z)                     │
                                                 │                    imu/orientation_euler z
                                                 ▼                       (heading) ────┘
                              inverse kinematics ──► feed-forward ──► motor/pwm_*      │
                                                                                       ▼
                                                                                 odom + TF

Subscribed topics:
  cmd_vel                 geometry_msgs/Twist           linear.x (m/s), angular.z (rad/s)
  imu/gyro                geometry_msgs/Vector3Stamped  rad/s, world frame (z = yaw rate)
  imu/orientation_euler   geometry_msgs/Vector3Stamped  rad, z = yaw (heading)
  control/speed_limit     std_msgs/Float64              % of the max velocities (0..100), e.g. a
                                                        safety node slowing down near obstacles

Published topics:
  motor/pwm_left, motor/pwm_right      std_msgs/Float64  duty cycle %, -100..100
  motor/en_left, motor/en_right        std_msgs/Bool     True while cmd_vel is fresh
  odom                                 nav_msgs/Odometry pose in odom_frame, twist in base_frame
  control/wheel_left/setpoint, ...     std_msgs/Float64  wheel speed setpoint, rad/s
  control/yaw_rate/setpoint            std_msgs/Float64  commanded yaw rate, rad/s (for tuning)
  control/yaw_rate/measured            std_msgs/Float64  gyro yaw rate, rad/s (for tuning)
  TF odom_frame -> base_frame (if publish_tf)

Parameters: geometry, limits, timeouts and gains (LIVE_PARAMETERS) can be changed while the
node runs (`ros2 param set`, rqt_reconfigure); the rest are read-only.

Safety: the motors are disabled and stopped if cmd_vel is not received for cmd_vel_timeout
seconds. Without IMU data for imu_timeout seconds the robot keeps driving open loop (no yaw
correction) and the odometry heading integrates the commanded angular velocity instead.
"""

import math
import time

import rclpy
from geometry_msgs.msg import TransformStamped, Twist, Vector3Stamped
from nav_msgs.msg import Odometry as OdometryMsg
from rcl_interfaces.msg import FloatingPointRange, ParameterDescriptor, SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.experimental import EventsExecutor
from std_msgs.msg import Bool, Float64
from tf2_ros import TransformBroadcaster

from control.kinematics import (DiffDriveKinematics, Odometry, limit_wheel_speeds,
                                normalize_angle, rate_limit)
from control.pid import PID, feed_forward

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
    "max_pwm": (100.0, 0.0, 100.0, "PWM limit, %"),
    # timeouts
    "cmd_vel_timeout": (0.5, 0.0, 5.0, "s without cmd_vel -> stop and disable (0 = off)"),
    "imu_timeout": (0.2, 0.0, 5.0, "s without IMU data -> open loop, heading from cmd (0 = off)"),
    # wheels, open loop: PWM = feedforward_gain * w + feedforward_offset * sign(w)
    "feedforward_gain": (5.0, 0.0, 100.0, "% per rad/s (~ 100 / no-load wheel speed)"),
    "feedforward_offset": (0.0, 0.0, 100.0, "static friction / deadband compensation, %"),
    # yaw rate PID with the gyro: output = angular velocity correction, rad/s
    "yaw_kp": (1.0, 0.0, 20.0, "rad/s of correction per rad/s of yaw rate error"),
    "yaw_ki": (5.0, 0.0, 100.0, "rad/s of correction per rad of accumulated heading error"),
    "yaw_kd": (0.0, 0.0, 5.0, "derivative gain"),
    "yaw_max_correction": (2.0, 0.0, 10.0, "limit of the yaw correction, rad/s"),
}

# Diagonal covariances published with the odometry (x, y, z, roll, pitch, yaw).
# z, roll and pitch are not estimated by a planar robot: a large value marks them as unknown.
# x, y are larger than with encoders: they come from the commanded speed.
POSE_COVARIANCE = (1e-2, 1e-2, 1e6, 1e6, 1e6, 1e-2)
TWIST_COVARIANCE = (1e-2, 1e-2, 1e6, 1e6, 1e6, 1e-3)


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
        self.yaw_pid = PID()  # gains and limits set by _apply_live_parameters

        # latest command, as received (limits are applied in the loop, so a live change of a
        # limit affects the command already being executed)
        self.cmd_linear = 0.0
        self.cmd_angular = 0.0
        self.last_cmd_time = None
        # runtime speed limit, % of the max velocities (control/speed_limit topic)
        self.speed_limit = 100.0
        self.enabled = False
        # latest IMU data
        self.gyro_z = 0.0
        self.last_gyro_time = None
        self.imu_yaw = 0.0
        self.last_yaw_time = None
        self.odom_yaw = None   # IMU yaw at the previous odometry step (None = restart from here)

        self.wheels = {}
        for side in SIDES:
            self.wheels[side] = {
                "setpoint": 0.0,      # rate-limited wheel speed setpoint, rad/s
                "pwm": 0.0,
                "pwm_pub": self.create_publisher(Float64, f"motor/pwm_{side}", 10),
                "en_pub": self.create_publisher(Bool, f"motor/en_{side}", 10),
                "setpoint_pub": self.create_publisher(Float64, f"control/wheel_{side}/setpoint", 10),
            }
        self.yaw_setpoint_pub = self.create_publisher(Float64, "control/yaw_rate/setpoint", 10)
        self.yaw_measured_pub = self.create_publisher(Float64, "control/yaw_rate/measured", 10)

        self.create_subscription(Twist, "cmd_vel", self._on_cmd_vel, 10)
        self.create_subscription(Float64, "control/speed_limit", self._on_speed_limit, 10)
        self.create_subscription(Vector3Stamped, "imu/gyro", self._on_gyro, 10)
        self.create_subscription(Vector3Stamped, "imu/orientation_euler", self._on_euler, 10)
        self.odom_pub = self.create_publisher(OdometryMsg, "odom", 10)
        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None

        self.last_update_time = None
        self._apply_live_parameters(live)
        self.add_on_set_parameters_callback(self._on_set_parameters)

        self.timer = self.create_timer(1.0 / rate_hz, self._update)
        self.get_logger().info(
            f"wheel radius {live['wheel_radius']} m, separation {live['wheel_separation']} m, "
            f"{rate_hz} Hz, no encoders: wheels open loop, yaw rate closed with the gyro, "
            f"max {live['max_linear_velocity']} m/s {live['max_angular_velocity']} rad/s, "
            f"feed-forward {live['feedforward_gain']} %/(rad/s) + {live['feedforward_offset']} %, "
            f"yaw PID kp={live['yaw_kp']} ki={live['yaw_ki']} kd={live['yaw_kd']}")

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
                                ("max_pwm", "max_pwm"),
                                ("cmd_vel_timeout", "cmd_vel_timeout"),
                                ("imu_timeout", "imu_timeout"),
                                ("feedforward_gain", "ff_gain"),
                                ("feedforward_offset", "ff_offset")):
            if name in values:
                setattr(self, attribute, values[name])
        for gain in ("kp", "ki", "kd"):
            if f"yaw_{gain}" in values:
                setattr(self.yaw_pid, gain, values[f"yaw_{gain}"])
        if "yaw_max_correction" in values:
            limit = values["yaw_max_correction"]
            self.yaw_pid.output_min, self.yaw_pid.output_max = -limit, limit
            self.yaw_pid.integral = self.yaw_pid._clamp(self.yaw_pid.integral)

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

    def _on_gyro(self, msg: Vector3Stamped):
        self.gyro_z = msg.vector.z
        self.last_gyro_time = time.monotonic()

    def _on_euler(self, msg: Vector3Stamped):
        self.imu_yaw = msg.vector.z
        self.last_yaw_time = time.monotonic()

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

    # --- control loop ---------------------------------------------------------------------

    @staticmethod
    def _is_fresh(last_time, now, timeout):
        return last_time is not None and (timeout <= 0.0 or now - last_time <= timeout)

    def _update(self):
        now = time.monotonic()
        dt = now - self.last_update_time if self.last_update_time is not None else 0.0
        self.last_update_time = now
        linear, angular = self._update_motors(dt, now)
        self._update_odometry(linear, angular, dt, now)

    def _update_motors(self, dt, now):
        """cmd_vel -> ramped wheel setpoints -> yaw correction -> feed-forward PWM.

        Returns the reference body velocity (v, w) after limits and ramp, for the odometry.
        """
        cmd_fresh = self._is_fresh(self.last_cmd_time, now, self.cmd_vel_timeout)
        if self.enabled and not cmd_fresh:
            self.get_logger().warning(f"no cmd_vel for {self.cmd_vel_timeout} s: motors disabled")
        self.enabled = cmd_fresh

        max_wheel = self.limits()[2]
        if cmd_fresh:
            # max_wheel_speed 0 disables the wheel limit; with a 0 % speed limit the command
            # is already (0, 0), so the wheel targets are 0 either way
            targets = limit_wheel_speeds(*self.kinematics.inverse(*self.limited_command()),
                                         max_wheel)
        else:
            targets = (0.0, 0.0)
        for wheel, target in zip(self.wheels.values(), targets):
            # without cmd_vel: stop at once, no ramp
            wheel["setpoint"] = (rate_limit(target, wheel["setpoint"], self.max_wheel_accel, dt)
                                 if cmd_fresh else 0.0)
        linear, angular = self.kinematics.forward(self.wheels["left"]["setpoint"],
                                                  self.wheels["right"]["setpoint"])

        gyro_ok = self._is_fresh(self.last_gyro_time, now, self.imu_timeout)
        moving = linear != 0.0 or angular != 0.0
        if moving and gyro_ok:
            # closed loop on the robot's rotation: the gyro sees what the wheels really do
            correction = self.yaw_pid.update(angular, self.gyro_z, dt)
            wheel_commands = limit_wheel_speeds(
                *self.kinematics.inverse(linear, angular + correction), max_wheel)
        else:
            if moving:
                self.get_logger().warning(
                    f"no imu/gyro for {self.imu_timeout} s: driving open loop",
                    throttle_duration_sec=2.0)
            # standing still (or no gyro): forget the integral so it cannot creep
            self.yaw_pid.reset()
            wheel_commands = (self.wheels["left"]["setpoint"], self.wheels["right"]["setpoint"])

        for wheel, command in zip(self.wheels.values(), wheel_commands):
            wheel["pwm"] = (feed_forward(command, self.ff_gain, self.ff_offset, self.max_pwm)
                            if moving else 0.0)
            # published every cycle: the motor driver has a watchdog that needs a steady stream
            wheel["pwm_pub"].publish(Float64(data=float(wheel["pwm"])))
            wheel["en_pub"].publish(Bool(data=self.enabled))
            wheel["setpoint_pub"].publish(Float64(data=float(wheel["setpoint"])))
        self.yaw_setpoint_pub.publish(Float64(data=float(angular)))
        self.yaw_measured_pub.publish(Float64(data=float(self.gyro_z if gyro_ok else 0.0)))
        return linear, angular

    def _update_odometry(self, linear, angular, dt, now):
        """Integrate the pose (commanded speed + IMU heading) and publish odom (+ TF)."""
        if self._is_fresh(self.last_yaw_time, now, self.imu_timeout):
            # heading change measured by the IMU since the previous step
            dtheta = 0.0 if self.odom_yaw is None else normalize_angle(self.imu_yaw - self.odom_yaw)
            self.odom_yaw = self.imu_yaw
        else:
            dtheta = None  # no IMU: integrate the commanded angular velocity
            self.odom_yaw = None
        gyro_ok = self._is_fresh(self.last_gyro_time, now, self.imu_timeout)
        pose = self.odometry.update_body(linear, self.gyro_z if gyro_ok else angular, dt, dtheta)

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
        # EventsExecutor: ~3x less CPU than the default executor (measured with
        # base_controller under a 150 Hz IMU), which matters on the Raspberry Pi
        executor = EventsExecutor()
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.stop()
        node.destroy_node()
        rclpy.try_shutdown()
