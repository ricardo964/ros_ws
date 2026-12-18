"""ArUco measurement without ROS: detection, pose (solvePnP IPPE_SQUARE) and derived values.

Camera frame (OpenCV): x right, y down, z forward. Marker frame: x right, y up, z out of the
marker towards the viewer. Corner order is the detector's: top-left, top-right, bottom-right,
bottom-left of the marker itself (not of the image), which is why the in-plane rotation can be
read from it.
"""

import math
from dataclasses import dataclass

import cv2
import numpy as np

MIN_OPENCV = (4, 7)


def check_opencv(cv2_module=cv2) -> None:
    """The ArucoDetector API exists since OpenCV 4.7; fail early with a clear message."""
    parts = cv2_module.__version__.split(".")
    try:
        version = (int(parts[0]), int(parts[1]))
    except (IndexError, ValueError) as error:
        raise RuntimeError(f"cannot parse the OpenCV version '{cv2_module.__version__}'") from error
    aruco = getattr(cv2_module, "aruco", None)
    if version < MIN_OPENCV or aruco is None or not hasattr(aruco, "ArucoDetector"):
        raise RuntimeError(
            f"OpenCV {cv2_module.__version__} has no cv2.aruco.ArucoDetector: install OpenCV >= "
            f"{MIN_OPENCV[0]}.{MIN_OPENCV[1]} with the aruco module (python3-opencv on "
            "Ubuntu 24.04+, or opencv-contrib-python)")


def make_detector(dictionary_name: str = "DICT_4X4_50") -> "cv2.aruco.ArucoDetector":
    dictionary_id = getattr(cv2.aruco, dictionary_name, None)
    if dictionary_id is None or not dictionary_name.startswith("DICT_"):
        raise ValueError(f"unknown ArUco dictionary '{dictionary_name}'")
    dictionary = cv2.aruco.getPredefinedDictionary(dictionary_id)
    return cv2.aruco.ArucoDetector(dictionary, cv2.aruco.DetectorParameters())


def marker_object_points(side_m: float) -> np.ndarray:
    """Corners in the marker frame, in the detector's order (TL, TR, BR, BL). `side_m` is the
    side of the BLACK square, without the white margin."""
    h = side_m / 2.0
    return np.array([(-h, h, 0.0), (h, h, 0.0), (h, -h, 0.0), (-h, -h, 0.0)], dtype=np.float64)


def estimate_pose(corners: np.ndarray, side_m: float, camera_matrix: np.ndarray,
                  dist_coeffs: np.ndarray) -> tuple[np.ndarray, np.ndarray] | None:
    ok, rvec, tvec = cv2.solvePnP(marker_object_points(side_m),
                                  corners.reshape(4, 1, 2).astype(np.float64),
                                  camera_matrix, dist_coeffs, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok:
        return None
    return rvec.reshape(3), tvec.reshape(3)


def distance_from_tvec(tvec) -> float:
    return float(np.linalg.norm(tvec))


def bearing_from_tvec(tvec) -> float:
    """Horizontal angle to the marker, + = left (REP-103)."""
    return math.atan2(-float(tvec[0]), float(tvec[2]))


def center_error(corners: np.ndarray, image_width: int) -> float:
    """(cx - W/2) / (W/2), cx = mean of the 4 corners; + = right of the image center."""
    cx = float(np.mean(corners.reshape(4, 2)[:, 0]))
    half = image_width / 2.0
    return max(-1.0, min(1.0, (cx - half) / half))


def in_plane_rotation_deg(corners: np.ndarray) -> float:
    """0/90/180/270: rotation of the marker in the image plane, counter-clockwise as seen by the
    camera, from the direction of its top edge (corner 0 -> corner 1)."""
    c = corners.reshape(4, 2)
    dx, dy = float(c[1, 0] - c[0, 0]), float(c[1, 1] - c[0, 1])
    angle = math.degrees(math.atan2(-dy, dx))  # image y points down
    return float((round(angle / 90.0) * 90) % 360)


def marker_yaw_from_rvec(rvec) -> float:
    """Yaw of the marker relative to the camera: 0 when it faces the camera squarely; positive
    when its normal points towards the camera's right (+x)."""
    rotation, _ = cv2.Rodrigues(np.asarray(rvec, dtype=np.float64).reshape(3, 1))
    normal = rotation[:, 2]   # marker +z (towards the viewer) in camera coordinates
    return math.atan2(float(normal[0]), -float(normal[2]))


def polygon_area(corners: np.ndarray) -> float:
    return float(abs(cv2.contourArea(corners.reshape(4, 2).astype(np.float32))))


@dataclass
class Measurement:
    id: int
    distance_m: float
    bearing_rad: float
    center_error_norm: float
    in_plane_rot_deg: float
    marker_yaw_rad: float
    area_px: float
    corners: np.ndarray
    rvec: np.ndarray
    tvec: np.ndarray


def measure_markers(gray: np.ndarray, detector, side_m: float, camera_matrix: np.ndarray,
                    dist_coeffs: np.ndarray, min_area_px: float) -> list[Measurement]:
    corners_list, ids, _rejected = detector.detectMarkers(gray)
    if ids is None:
        return []
    width = gray.shape[1]
    measurements = []
    for corners, marker_id in zip(corners_list, ids.flatten(), strict=True):
        corners = corners.reshape(4, 2)
        area = polygon_area(corners)
        if area < min_area_px:
            continue
        pose = estimate_pose(corners, side_m, camera_matrix, dist_coeffs)
        if pose is None:
            continue
        rvec, tvec = pose
        measurements.append(Measurement(
            id=int(marker_id), distance_m=distance_from_tvec(tvec),
            bearing_rad=bearing_from_tvec(tvec), center_error_norm=center_error(corners, width),
            in_plane_rot_deg=in_plane_rotation_deg(corners),
            marker_yaw_rad=marker_yaw_from_rvec(rvec), area_px=area, corners=corners,
            rvec=rvec, tvec=tvec))
    return measurements


@dataclass
class _Track:
    bearing: float
    distance: float
    last_seen: float


class DistanceTracker:
    """EMA of the distance per marker track.

    A plain per-id EMA would mix two markers with the same id seen at once (the mission allows
    the same id at different places), so detections are matched to tracks of the same id by
    bearing (nearest within `gate_rad`); an unmatched detection starts a new track, and tracks
    not seen for `max_age_s` are dropped.
    """

    def __init__(self, alpha: float, gate_rad: float = 0.2, max_age_s: float = 0.5):
        if not 0.0 < alpha <= 1.0:
            raise ValueError("distance_ema_alpha must be in (0, 1]")
        self.alpha = alpha
        self.gate_rad = gate_rad
        self.max_age_s = max_age_s
        self.tracks: dict[int, list[_Track]] = {}

    def update(self, measurements: list[Measurement], now: float) -> list[float]:
        for marker_id in list(self.tracks):
            self.tracks[marker_id] = [t for t in self.tracks[marker_id]
                                      if now - t.last_seen <= self.max_age_s]
        filtered = []
        used: set[int] = set()
        for m in measurements:
            tracks = self.tracks.setdefault(m.id, [])
            candidates = [(abs(t.bearing - m.bearing_rad), i) for i, t in enumerate(tracks)
                          if id(t) not in used and abs(t.bearing - m.bearing_rad) < self.gate_rad]
            if candidates:
                track = tracks[min(candidates)[1]]
                track.distance += self.alpha * (m.distance_m - track.distance)
                track.bearing = m.bearing_rad
                track.last_seen = now
            else:
                track = _Track(m.bearing_rad, m.distance_m, now)
                tracks.append(track)
            used.add(id(track))
            filtered.append(track.distance)
        return filtered
