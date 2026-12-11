"""Visual localization node: corrects the odometry drift with the camera (ORB + bag of words +
triangulated keyframe map + PnP, see localizer.py).

It is a localization layer between control and navigation: control keeps publishing odom
(which drifts), this node publishes the correction map -> odom, like any ROS localization
(REP 105), and the corrected pose:

    camera/image_raw ─┐
    camera/camera_info┼─► VisualLocalizer (rate_hz) ──► correction map -> odom
    odom ─────────────┘                                     │
    odom ─────────────────────────────► correction ∘ odom ──┴─► TF map -> odom
                                                              localization/odometry (map frame)

Subscribed topics:
  camera/image_raw     sensor_msgs/Image       mono8, rgb8, bgr8, rgba8, bgra8, yuv422(_yuy2)
  camera/camera_info   sensor_msgs/CameraInfo  intrinsics K and distortion D
  odom                 nav_msgs/Odometry       odometry pose (from control)

Published topics:
  TF map_frame -> odom_frame             drift correction (if publish_tf)
  localization/odometry  nav_msgs/Odometry       corrected robot pose in map_frame (at odom rate)
  localization/camera_pose geometry_msgs/PoseStamped  robot pose measured by the camera, when found
  localization/map_points sensor_msgs/PointCloud2    triangulated 3D points (1 Hz, for RViz)
  localization/status   std_msgs/String           keyframes, map points, last inliers

Images are processed at most rate_hz times per second in their own thread, so the odometry
and the TF keep flowing while a frame is processed. Each image is paired with the odometry
sample closest to its timestamp.

The bag-of-words vocabulary is loaded from vocabulary_path if it exists; otherwise it is trained
from the first keyframes and saved there, so the next runs start with it.
"""

import collections
import math
import os
import threading
from dataclasses import fields

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header, String
from tf2_ros import TransformBroadcaster

from localizacion.features import OrbExtractor
from localizacion.geometry import camera_extrinsic, se2_compose
from localizacion.localizer import LocalizerConfig, VisualLocalizer
from localizacion.vocabulary import Vocabulary


def yaw_from_quaternion(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def image_to_gray(msg) -> np.ndarray:
    """sensor_msgs/Image -> grayscale uint8 array (without cv_bridge)."""
    import cv2

    rows = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
    w, encoding = msg.width, msg.encoding.lower()
    if encoding in ("mono8", "8uc1"):
        return rows[:, :w].copy()
    conversions = {"rgb8": (3, cv2.COLOR_RGB2GRAY), "bgr8": (3, cv2.COLOR_BGR2GRAY),
                   "rgba8": (4, cv2.COLOR_RGBA2GRAY), "bgra8": (4, cv2.COLOR_BGRA2GRAY)}
    if encoding in conversions:
        channels, code = conversions[encoding]
        return cv2.cvtColor(rows[:, :w * channels].reshape(msg.height, w, channels), code)
    if encoding in ("yuv422_yuy2", "yuyv"):   # Y U Y V: luminance on even bytes
        return rows[:, 0:2 * w:2].copy()
    if encoding in ("yuv422", "uyvy"):        # U Y V Y: luminance on odd bytes
        return rows[:, 1:2 * w:2].copy()
    raise ValueError(f"unsupported image encoding '{msg.encoding}'")


class VisualLocalizerNode(Node):
    def __init__(self, **kwargs):
        super().__init__("visual_localizer", **kwargs)
        p = self.declare_parameter
        rate_hz = p("rate_hz", 5.0).value
        # camera_link pose in base_link: x, y, z (m), roll, pitch, yaw (rad)
        camera = p("camera_pose", [0.08, 0.0, 0.15, 0.0, 0.0, 0.0]).value
        self.map_frame = p("map_frame", "map").value
        self.odom_frame = p("odom_frame", "odom").value
        self.base_frame = p("base_frame", "base_link").value
        self.publish_tf = p("publish_tf", True).value
        self.pairing_tolerance = p("pairing_tolerance", 0.15).value   # s, image <-> odom
        self.vocabulary_path = os.path.expanduser(p("vocabulary_path", "").value)
        extractor = OrbExtractor(n_features=p("orb_features", 500).value,
                                 fast_threshold=p("orb_fast_threshold", 20).value,
                                 n_levels=p("orb_levels", 8).value,
                                 scale_factor=p("orb_scale_factor", 1.2).value)
        # every LocalizerConfig field is a parameter with the same name
        config = LocalizerConfig(**{f.name: p(f.name, f.default).value
                                    for f in fields(LocalizerConfig)})

        vocabulary = None
        if self.vocabulary_path and os.path.exists(self.vocabulary_path):
            vocabulary = Vocabulary.load(self.vocabulary_path, config.kd_trees, config.kd_checks)
            self.get_logger().info(
                f"vocabulary: {vocabulary.size} words from {self.vocabulary_path}")
        self.vocabulary_saved = vocabulary is not None
        self.localizer = VisualLocalizer(camera_extrinsic(*camera), config=config,
                                         extractor=extractor, vocabulary=vocabulary)

        self.lock = threading.Lock()
        self.odom_history = collections.deque(maxlen=200)  # (stamp ns, (x, y, theta))
        self.latest_image = None
        self.last_inliers = 0

        self.odom_pub = self.create_publisher(Odometry, "localization/odometry", 10)
        self.camera_pose_pub = self.create_publisher(PoseStamped, "localization/camera_pose", 10)
        self.points_pub = self.create_publisher(PointCloud2, "localization/map_points", 1)
        self.status_pub = self.create_publisher(String, "localization/status", 10)
        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None

        self.create_subscription(Odometry, "odom", self._on_odom, 50)
        self.create_subscription(CameraInfo, "camera/camera_info", self._on_camera_info, 1)
        self.create_subscription(Image, "camera/image_raw", self._on_image, 1)
        # image processing in its own callback group: runs in parallel with the odometry
        self.timer = self.create_timer(1.0 / rate_hz, self._process,
                                       callback_group=MutuallyExclusiveCallbackGroup())
        # the point cloud can be large: its own group, so it never delays odom and the TF
        self.points_timer = self.create_timer(1.0, self._publish_points,
                                              callback_group=MutuallyExclusiveCallbackGroup())
        self.get_logger().info(
            f"camera at {camera} in {self.base_frame}, {rate_hz} Hz, "
            f"correction {self.map_frame} -> {self.odom_frame}")

    # --- inputs ---------------------------------------------------------------------------

    def _on_camera_info(self, msg: CameraInfo):
        if self.localizer.k is None and msg.k[0] > 0.0:   # K = 0: uncalibrated camera
            d = np.array(msg.d) if len(msg.d) else np.zeros(5)
            self.localizer.set_camera(np.array(msg.k).reshape(3, 3), d)
            self.get_logger().info(f"camera intrinsics fx={msg.k[0]:.1f} fy={msg.k[4]:.1f}")

    def _on_image(self, msg: Image):
        with self.lock:
            self.latest_image = msg

    def _on_odom(self, msg: Odometry):
        pose = (msg.pose.pose.position.x, msg.pose.pose.position.y,
                yaw_from_quaternion(msg.pose.pose.orientation))
        stamp = rclpy.time.Time.from_msg(msg.header.stamp).nanoseconds
        with self.lock:
            self.odom_history.append((stamp, pose))
        self._publish_corrected(msg, pose)

    def _odom_at(self, stamp_ns):
        """Odometry pose closest in time to an image.

        If no sample is within pairing_tolerance (e.g. the camera stamps with another clock,
        or the Pi's clock jumped when NTP synced) the latest one is used, with a warning.
        """
        with self.lock:
            if not self.odom_history:
                return None
            stamp, pose = min(self.odom_history, key=lambda sample: abs(sample[0] - stamp_ns))
            latest = self.odom_history[-1][1]
        if abs(stamp - stamp_ns) > self.pairing_tolerance * 1e9:
            self.get_logger().warning(
                f"image and odom stamps differ by {abs(stamp - stamp_ns) / 1e9:.2f} s: "
                "using the latest odom", throttle_duration_sec=10.0)
            return latest
        return pose

    # --- processing -----------------------------------------------------------------------

    def _process(self):
        with self.lock:
            msg, self.latest_image = self.latest_image, None
        if msg is None or self.localizer.k is None:
            return
        odom_pose = self._odom_at(rclpy.time.Time.from_msg(msg.header.stamp).nanoseconds)
        if odom_pose is None:
            return
        try:
            gray = image_to_gray(msg)
        except ValueError as error:
            self.get_logger().error(str(error), throttle_duration_sec=5.0)
            return
        try:
            result = self.localizer.process(gray, odom_pose)
        except Exception as error:   # e.g. cv2.error: an exception would stop the node
            self.get_logger().error(f"localizer failed on a frame: {error}",
                                    throttle_duration_sec=5.0)
            return

        if result.localized:
            self.last_inliers = result.inliers
            pose = PoseStamped()
            pose.header = Header(stamp=msg.header.stamp, frame_id=self.map_frame)
            x, y, theta = result.measured_pose
            pose.pose.position.x, pose.pose.position.y = x, y
            pose.pose.orientation.z, pose.pose.orientation.w = math.sin(theta / 2), math.cos(theta / 2)
            self.camera_pose_pub.publish(pose)
        self.status_pub.publish(String(data=(
            f"keyframes {len(self.localizer.keyframes)}, points {len(self.localizer.map_points)}, "
            f"{'localized' if result.localized else 'not localized'}, inliers {result.inliers}")))
        self._save_vocabulary()

    def _save_vocabulary(self):
        """Save the vocabulary once, after the localizer has trained it."""
        if self.vocabulary_saved or self.localizer.vocabulary is None or not self.vocabulary_path:
            return
        self.vocabulary_saved = True
        try:
            os.makedirs(os.path.dirname(self.vocabulary_path) or ".", exist_ok=True)
            self.localizer.vocabulary.save(self.vocabulary_path)
            self.get_logger().info(f"vocabulary trained and saved to {self.vocabulary_path}")
        except OSError as error:
            self.get_logger().warning(f"cannot save the vocabulary: {error}")

    # --- outputs --------------------------------------------------------------------------

    def _publish_corrected(self, msg: Odometry, odom_pose):
        correction = self.localizer.correction
        x, y, theta = se2_compose(correction, odom_pose)
        corrected = Odometry()
        corrected.header = Header(stamp=msg.header.stamp, frame_id=self.map_frame)
        corrected.child_frame_id = msg.child_frame_id or self.base_frame
        corrected.pose.pose.position.x, corrected.pose.pose.position.y = x, y
        corrected.pose.pose.orientation.z = math.sin(theta / 2)
        corrected.pose.pose.orientation.w = math.cos(theta / 2)
        corrected.pose.covariance = msg.pose.covariance
        corrected.twist = msg.twist   # velocities are in base_link: unchanged
        self.odom_pub.publish(corrected)

        if self.tf_broadcaster is not None:
            tf = TransformStamped()
            tf.header = Header(stamp=msg.header.stamp, frame_id=self.map_frame)
            tf.child_frame_id = self.odom_frame
            tf.transform.translation.x, tf.transform.translation.y = correction[0], correction[1]
            tf.transform.rotation.z = math.sin(correction[2] / 2)
            tf.transform.rotation.w = math.cos(correction[2] / 2)
            self.tf_broadcaster.sendTransform(tf)

    def _publish_points(self):
        positions = self.localizer.map_points.positions.copy()   # the map grows meanwhile
        if len(positions) == 0:
            return
        header = Header(stamp=self.get_clock().now().to_msg(), frame_id=self.map_frame)
        self.points_pub.publish(point_cloud2.create_cloud_xyz32(header, positions.astype(np.float32)))


def main(args=None):
    rclpy.init(args=args)
    node = VisualLocalizerNode()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
