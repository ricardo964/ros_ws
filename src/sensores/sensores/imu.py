"""MPU-6050 IMU node (I2C).

Published topics:
  imu/raw_acc      geometry_msgs/Vector3Stamped    m/s^2, sensor axes (imu_frame), as read
  imu/raw_gyro     geometry_msgs/Vector3Stamped    rad/s, sensor axes (imu_frame), as read
  imu/orientation  geometry_msgs/QuaternionStamped base_frame orientation in world_frame (Mahony)
  imu/orientation_euler geometry_msgs/Vector3Stamped same orientation as x = roll, y = pitch,
                                                   z = yaw (rad, ZYX convention)
  imu/acc          geometry_msgs/Vector3Stamped    m/s^2, linear acceleration of the base_frame
                                                   origin in world_frame, gravity removed
  imu/gyro         geometry_msgs/Vector3Stamped    rad/s, angular velocity in world_frame
  imu/data_raw     sensor_msgs/Imu                 acc (m/s^2) and gyro (rad/s) rotated to
                                                   base_frame axes, gyro bias NOT removed, no
                                                   orientation (orientation_covariance[0] = -1);
                                                   input of navigation_node, which runs its own
                                                   bias calibration and Mahony filter

Processing per sample:
  1. gyro bias (averaged at startup with the robot still) is subtracted.
  2. Mounting: sensor axes -> robot axes (rotation mount_rpy).
  3. Lever arm: the IMU is at mount_xyz from the robot origin, so its acceleration includes
     alpha x r + omega x (omega x r); it is removed to get the origin's acceleration.
  4. Mahony filter -> orientation; acc and gyro are rotated to world_frame with it.
"""

import math
import time

import rclpy
from geometry_msgs.msg import QuaternionStamped, TransformStamped, Vector3Stamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.experimental import EventsExecutor
from sensor_msgs.msg import Imu as ImuMsg
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from sensores.filters import ExponentialLowPass, MahonyFilter
from sensores.mpu6050 import GRAVITY, MPU6050
from sensores.rotations import (euler_from_quaternion, lever_arm_compensation,
                                matrix_from_quaternion, matrix_from_rpy, quaternion_from_rpy,
                                rotate)


class Imu(Node):
    def __init__(self, **kwargs):
        super().__init__("imu", **kwargs)
        i2c_bus = self.declare_parameter("i2c_bus", 1).value
        address = self.declare_parameter("address", 0x68).value
        rate_hz = self.declare_parameter("rate_hz", 150.0).value
        accel_range_g = self.declare_parameter("accel_range_g", 4).value
        gyro_range_dps = self.declare_parameter("gyro_range_dps", 500).value
        dlpf_hz = self.declare_parameter("dlpf_hz", 44).value
        kp = self.declare_parameter("mahony_kp", 1.0).value
        ki = self.declare_parameter("mahony_ki", 0.0).value
        calibration_samples = self.declare_parameter("calibration_samples", 300).value
        angular_accel_alpha = self.declare_parameter("angular_accel_alpha", 0.1).value
        # sensor x forward, y up, z right -> robot x forward, y left, z up: +90° about x
        mount_rpy = self.declare_parameter("mount_rpy", [math.pi / 2, 0.0, 0.0]).value
        self.mount_xyz = tuple(self.declare_parameter("mount_xyz", [0.0, 0.0, 0.07]).value)
        self.base_frame = self.declare_parameter("base_frame", "base_link").value
        self.imu_frame = self.declare_parameter("imu_frame", "imu_link").value
        self.world_frame = self.declare_parameter("world_frame", "odom").value
        # TF world_frame -> base_frame with the Mahony orientation (rotation only: there is no
        # odometry, the translation is always 0). Lets RViz show the attitude. 0 disables it.
        tf_rate_hz = float(self.declare_parameter("tf_rate_hz", 30.0).value)
        self.tf_period = 1.0 / tf_rate_hz if tf_rate_hz > 0.0 else None
        self.last_tf_time = None

        self.sensor_to_base = matrix_from_rpy(*mount_rpy)
        self.mahony = MahonyFilter(kp, ki)
        self.angular_accel_filters = [ExponentialLowPass(angular_accel_alpha) for _ in range(3)]
        self.last_gyro = None
        self.last_time = None

        self.mpu = MPU6050(i2c_bus, address, accel_range_g, gyro_range_dps, dlpf_hz,
                           sample_rate_hz=max(rate_hz, 200))
        if self.mpu.who_am_i != 0x68:
            self.get_logger().warning(f"WHO_AM_I = 0x{self.mpu.who_am_i:02x} (expected 0x68): clone?")

        self.vector_publishers = {
            name: self.create_publisher(Vector3Stamped, f"imu/{name}", 10)
            for name in ("raw_acc", "raw_gyro", "acc", "gyro", "orientation_euler")
        }
        self.orientation_publisher = self.create_publisher(QuaternionStamped, "imu/orientation", 10)
        self.data_raw_publisher = self.create_publisher(ImuMsg, "imu/data_raw", 10)

        self._publish_mount_transform(mount_rpy)
        self.orientation_tf_broadcaster = TransformBroadcaster(self) if self.tf_period else None
        self.gyro_bias = self._calibrate_gyro(calibration_samples, rate_hz)

        self.timer = self.create_timer(1.0 / rate_hz, self._update)
        self.get_logger().info(
            f"MPU-6050 on /dev/i2c-{i2c_bus} @0x{address:02x}, {rate_hz} Hz, "
            f"±{accel_range_g} g, ±{gyro_range_dps} °/s, mount rpy={mount_rpy} xyz={self.mount_xyz}")

    def _publish_mount_transform(self, mount_rpy):
        """Static TF base_frame -> imu_frame (where and how the sensor is mounted)."""
        self.tf_broadcaster = StaticTransformBroadcaster(self)
        tf = TransformStamped()
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.header.frame_id = self.base_frame
        tf.child_frame_id = self.imu_frame
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = \
            self.mount_xyz
        w, x, y, z = quaternion_from_rpy(*mount_rpy)
        tf.transform.rotation.w, tf.transform.rotation.x = w, x
        tf.transform.rotation.y, tf.transform.rotation.z = y, z
        self.tf_broadcaster.sendTransform(tf)

    def _calibrate_gyro(self, samples, rate_hz):
        """Average gyro (sensor axes) with the robot still."""
        if samples <= 0:
            return (0.0, 0.0, 0.0)
        self.get_logger().info(f"calibrating gyro bias ({samples} samples): keep the robot still")
        total = [0.0, 0.0, 0.0]
        for _ in range(samples):
            _, gyro, _ = self.mpu.read()
            for i in range(3):
                total[i] += gyro[i]
            time.sleep(1.0 / rate_hz)
        bias = tuple(t / samples for t in total)
        self.get_logger().info("gyro bias [rad/s]: " + ", ".join(f"{b:+.4f}" for b in bias))
        return bias

    def _update(self):
        try:
            acc_sensor, gyro_sensor, _ = self.mpu.read()
        except OSError as error:
            self.get_logger().warning(f"I2C read failed: {error}", throttle_duration_sec=1.0)
            return
        now = time.monotonic()
        dt = now - self.last_time if self.last_time is not None else 0.0
        self.last_time = now
        stamp = self.get_clock().now().to_msg()

        self._publish_vector("raw_acc", acc_sensor, self.imu_frame, stamp)
        self._publish_vector("raw_gyro", gyro_sensor, self.imu_frame, stamp)
        self._publish_data_raw(rotate(self.sensor_to_base, acc_sensor),
                               rotate(self.sensor_to_base, gyro_sensor), stamp)
        if dt <= 0.0:
            return

        gyro_unbiased = tuple(g - b for g, b in zip(gyro_sensor, self.gyro_bias))
        acc_base = rotate(self.sensor_to_base, acc_sensor)
        gyro_base = rotate(self.sensor_to_base, gyro_unbiased)

        # lever arm: acceleration of the robot origin from the one measured at mount_xyz
        if self.last_gyro is None:
            self.last_gyro = gyro_base
        angular_accel = tuple(f.update((g - g0) / dt) for f, g, g0
                              in zip(self.angular_accel_filters, gyro_base, self.last_gyro))
        self.last_gyro = gyro_base
        acc_origin = lever_arm_compensation(acc_base, gyro_base, angular_accel, self.mount_xyz)

        q = self.mahony.update(gyro_base, acc_origin, dt)
        base_to_world = matrix_from_quaternion(q)
        acc_world = rotate(base_to_world, acc_origin)
        acc_world = (acc_world[0], acc_world[1], acc_world[2] - GRAVITY)
        gyro_world = rotate(base_to_world, gyro_base)

        orientation = QuaternionStamped()
        orientation.header.stamp = stamp
        orientation.header.frame_id = self.world_frame
        orientation.quaternion.w, orientation.quaternion.x = q[0], q[1]
        orientation.quaternion.y, orientation.quaternion.z = q[2], q[3]
        self.orientation_publisher.publish(orientation)
        self._publish_orientation_transform(q, stamp, now)
        self._publish_vector("orientation_euler", euler_from_quaternion(q), self.world_frame, stamp)
        self._publish_vector("acc", acc_world, self.world_frame, stamp)
        self._publish_vector("gyro", gyro_world, self.world_frame, stamp)

    def _publish_orientation_transform(self, q, stamp, now):
        if self.orientation_tf_broadcaster is None:
            return
        # 5 % slack: at 150 Hz, five samples are 1/30 s give or take rounding
        if self.last_tf_time is not None and now - self.last_tf_time < 0.95 * self.tf_period:
            return
        self.last_tf_time = now
        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = self.world_frame
        tf.child_frame_id = self.base_frame
        tf.transform.rotation.w, tf.transform.rotation.x = q[0], q[1]
        tf.transform.rotation.y, tf.transform.rotation.z = q[2], q[3]
        self.orientation_tf_broadcaster.sendTransform(tf)

    def _publish_data_raw(self, acc_base, gyro_base, stamp):
        msg = ImuMsg()
        msg.header.stamp = stamp
        msg.header.frame_id = self.base_frame
        msg.orientation_covariance[0] = -1.0  # no orientation in this message (REP-145)
        msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = \
            (float(v) for v in gyro_base)
        msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = \
            (float(v) for v in acc_base)
        self.data_raw_publisher.publish(msg)

    def _publish_vector(self, name, vector, frame_id, stamp):
        msg = Vector3Stamped()
        msg.header.stamp = stamp
        msg.header.frame_id = frame_id
        msg.vector.x, msg.vector.y, msg.vector.z = (float(v) for v in vector)
        self.vector_publishers[name].publish(msg)

    def destroy_node(self):
        self.mpu.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = Imu()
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
