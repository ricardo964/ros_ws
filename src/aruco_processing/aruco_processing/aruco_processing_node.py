"""aruco_processing_node: detects ArUco markers and measures them. It measures, it does not decide.

Subscribed:
  camera/image_raw     sensor_msgs/Image        (KEEP_LAST 1: always the most recent frame)
  camera/camera_info   sensor_msgs/CameraInfo   intrinsics; YAML defaults until it arrives
Published:
  aruco/detections     robot_interfaces/ArucoDetectionArray   every processed frame (maybe empty)
  aruco/debug_image    sensor_msgs/Image (bgr8)               only if debug_image is true

The image callback only stores the frame; a worker thread processes the latest one, so a slow
frame never queues up stale images (older frames are dropped).
"""

import signal
import threading
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from robot_interfaces.msg import ArucoDetection, ArucoDetectionArray
from sensor_msgs.msg import CameraInfo, Image

from aruco_processing.geometry import (DistanceTracker, Measurement, check_opencv, make_detector,
                                       measure_markers)

# Logitech C270 at 640x360 (config/webcam_calibration.yaml)
DEFAULT_CAMERA_MATRIX = [722.95, 0.0, 321.85, 0.0, 724.15, 188.45, 0.0, 0.0, 1.0]
DEFAULT_DIST_COEFFS = [0.092, 0.174, 0.0025, 0.0026, -1.43]


class ArucoProcessingNode(Node):
    def __init__(self, **kwargs):
        super().__init__("aruco_processing_node", **kwargs)
        check_opencv()

        def p(name, default):
            return self.declare_parameter(name, default).value

        # side of the black square, without the white margin (was aruco_marke_side_lenght)
        self.marker_size_m = float(p("marker_size_m", 0.193))
        dictionary = str(p("aruco_dictionary", "DICT_4X4_50"))
        self.default_k = np.array(p("default_camera_matrix", DEFAULT_CAMERA_MATRIX),
                                  dtype=np.float64).reshape(3, 3)
        self.default_d = np.array(p("default_dist_coeffs", DEFAULT_DIST_COEFFS), dtype=np.float64)
        self.min_area_px = float(p("min_area_px", 400.0))
        alpha = float(p("distance_ema_alpha", 0.5))
        self.debug_image = bool(p("debug_image", False))
        self.camera_info_timeout_s = float(p("camera_info_timeout_s", 2.0))
        track_gate_rad = float(p("track_gate_rad", 0.2))
        track_max_age_s = float(p("track_max_age_s", 0.5))
        if self.marker_size_m <= 0.0:
            raise ValueError("marker_size_m must be > 0")

        self.detector = make_detector(dictionary)
        self.tracker = DistanceTracker(alpha, track_gate_rad, track_max_age_s)
        self.bridge = CvBridge()
        self.camera_matrix: np.ndarray | None = None
        self.dist_coeffs: np.ndarray | None = None
        self.info_size: tuple[int, int] | None = None
        self.start_time = time.monotonic()
        self.warned_defaults = False

        latest_only = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                                 reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, "camera/image_raw", self._on_image, latest_only)
        self.create_subscription(CameraInfo, "camera/camera_info", self._on_camera_info,
                                 qos_profile_sensor_data)
        self.publisher = self.create_publisher(ArucoDetectionArray, "aruco/detections", 10)
        self.debug_publisher = (self.create_publisher(Image, "aruco/debug_image", 1)
                                if self.debug_image else None)

        self.lock = threading.Lock()
        self.new_frame = threading.Condition(self.lock)
        self.latest: Image | None = None
        self.dropped = 0
        self.running = True
        self.worker = threading.Thread(target=self._work, daemon=True)
        self.worker.start()
        self.last_image_time: float | None = None
        # also wakes spin() regularly, so SIGINT/SIGTERM are handled even without images
        self.health_timer = self.create_timer(1.0, self._check_images)
        self.get_logger().info(
            f"OpenCV {cv2.__version__}, {dictionary}, marker side {self.marker_size_m} m, "
            f"min area {self.min_area_px} px^2, debug image {self.debug_image}")

    # --- callbacks (executor thread): never block ----------------------------------------------

    def _on_camera_info(self, msg: CameraInfo) -> None:
        k = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        if k[0, 0] <= 0.0:
            return   # uncalibrated camera_info: keep the defaults
        with self.lock:
            self.camera_matrix = k
            self.dist_coeffs = np.array(msg.d, dtype=np.float64) if len(msg.d) else \
                np.zeros(5)
            self.info_size = (msg.width, msg.height)

    def _check_images(self) -> None:
        last = self.last_image_time
        if last is None or time.monotonic() - last > 2.0:
            self.get_logger().warning("no images on camera/image_raw",
                                      throttle_duration_sec=10.0)

    def _on_image(self, msg: Image) -> None:
        self.last_image_time = time.monotonic()
        with self.lock:
            if self.latest is not None:
                self.dropped += 1   # the worker did not get to it: keep only the newest
            self.latest = msg
            self.new_frame.notify()

    # --- worker thread -------------------------------------------------------------------------

    def _work(self) -> None:
        while self.running:
            with self.lock:
                while self.latest is None and self.running:
                    self.new_frame.wait(timeout=0.5)
                msg, self.latest = self.latest, None
                k, d, size = self.camera_matrix, self.dist_coeffs, self.info_size
            if msg is None:
                continue
            try:
                self._process(msg, k, d, size)
            except Exception as error:  # noqa: BLE001 - keep the worker alive, report it
                self.get_logger().error(f"frame processing failed: {error}",
                                        throttle_duration_sec=2.0)

    def _intrinsics(self, k, d, size, width, height):
        if k is None:
            if (not self.warned_defaults
                    and time.monotonic() - self.start_time > self.camera_info_timeout_s):
                self.get_logger().warning(
                    "no camera/camera_info: using the default intrinsics from the parameters, "
                    "distances are approximate")
                self.warned_defaults = True
            return self.default_k, self.default_d
        if size is not None and size != (width, height):
            self.get_logger().warning(
                f"image {width}x{height} but camera_info is for {size[0]}x{size[1]}: "
                "distances will be wrong", throttle_duration_sec=10.0)
        return k, d

    def _process(self, msg: Image, k, d, size) -> None:
        gray = self.bridge.imgmsg_to_cv2(msg, desired_encoding="mono8")
        k, d = self._intrinsics(k, d, size, msg.width, msg.height)
        measurements = measure_markers(gray, self.detector, self.marker_size_m, k, d,
                                       self.min_area_px)
        stamp_s = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        distances = self.tracker.update(measurements, stamp_s)

        out = ArucoDetectionArray()
        out.header = msg.header
        for m, distance in zip(measurements, distances, strict=True):
            det = ArucoDetection()
            det.stamp = msg.header.stamp
            det.id = m.id
            det.distance_m = float(distance)
            det.bearing_rad = float(m.bearing_rad)
            det.center_error_norm = float(m.center_error_norm)
            det.in_plane_rot_deg = float(m.in_plane_rot_deg)
            det.marker_yaw_rad = float(m.marker_yaw_rad)
            det.area_px = float(m.area_px)
            out.detections.append(det)
        self.publisher.publish(out)
        if self.debug_publisher is not None:
            self._publish_debug(msg, measurements, distances, k, d)

    def _publish_debug(self, msg: Image, measurements: list[Measurement], distances, k, d):
        image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        if measurements:
            cv2.aruco.drawDetectedMarkers(
                image, [m.corners.reshape(1, 4, 2).astype(np.float32) for m in measurements],
                np.array([[m.id] for m in measurements], dtype=np.int32))
        for m, distance in zip(measurements, distances, strict=True):
            cv2.drawFrameAxes(image, k, d, m.rvec, m.tvec, self.marker_size_m / 2.0)
            x, y = m.corners[0].astype(int)
            cv2.putText(image, f"id {m.id} {distance:.2f} m {np.degrees(m.bearing_rad):+.0f} deg",
                        (int(x), max(15, int(y) - 10)), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                        (0, 255, 0), 1, cv2.LINE_AA)
        debug = self.bridge.cv2_to_imgmsg(image, encoding="bgr8")
        debug.header = msg.header
        self.debug_publisher.publish(debug)

    def destroy_node(self):
        self.running = False
        with self.lock:
            self.new_frame.notify()
        self.worker.join(timeout=1.0)
        super().destroy_node()


def _raise_keyboard_interrupt(_signum, _frame):
    raise KeyboardInterrupt


def main(args=None):
    # SIGINT/SIGTERM end spin() cleanly (rclpy's own handlers shut the context down under it)
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, _raise_keyboard_interrupt)
    signal.signal(signal.SIGTERM, _raise_keyboard_interrupt)
    node = ArucoProcessingNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
