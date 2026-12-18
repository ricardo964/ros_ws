import math

import cv2
import numpy as np
import pytest

from aruco_processing.geometry import (DistanceTracker, Measurement, bearing_from_tvec,
                                       center_error, check_opencv, in_plane_rotation_deg,
                                       make_detector, marker_object_points, marker_yaw_from_rvec,
                                       measure_markers)

K = np.array([[722.95, 0.0, 320.0], [0.0, 724.15, 180.0], [0.0, 0.0, 1.0]])
NO_DIST = np.zeros(5)
SIDE = 0.193
W, H = 640, 360


def render(marker_id, rvec, tvec, size=(W, H)):
    """Synthetic grayscale image of a DICT_4X4_50 marker at a known pose (no distortion)."""
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    pixels = 600
    marker = cv2.aruco.generateImageMarker(dictionary, marker_id, pixels)  # black square only
    src = np.array([(0, 0), (pixels, 0), (pixels, pixels), (0, pixels)], dtype=np.float32)
    dst, _ = cv2.projectPoints(marker_object_points(SIDE), np.asarray(rvec, float),
                               np.asarray(tvec, float), K, NO_DIST)
    homography = cv2.getPerspectiveTransform(src, dst.reshape(4, 2).astype(np.float32))
    canvas = np.full((size[1], size[0]), 255, np.uint8)
    warped = cv2.warpPerspective(marker, homography, size, borderValue=255)
    mask = cv2.warpPerspective(np.full_like(marker, 255), homography, size, borderValue=0)
    canvas[mask > 0] = warped[mask > 0]
    return canvas


FACING = (math.pi, 0.0, 0.0)  # marker z towards the camera


def detect(image):
    return measure_markers(image, make_detector("DICT_4X4_50"), SIDE, K, NO_DIST, 400.0)


def test_opencv_version_ok():
    check_opencv()


def test_opencv_version_too_old():
    class Old:
        __version__ = "4.5.1"
        aruco = None
    with pytest.raises(RuntimeError, match="ArucoDetector"):
        check_opencv(Old)


def test_unknown_dictionary():
    with pytest.raises(ValueError):
        make_detector("DICT_NOPE")


@pytest.mark.parametrize("tvec", [(0.0, 0.0, 0.8), (0.12, 0.02, 1.0), (-0.15, -0.03, 1.4)])
def test_distance_and_bearing_from_rendered_marker(tvec):
    found = detect(render(7, FACING, tvec))
    assert len(found) == 1
    m = found[0]
    assert m.id == 7
    assert m.distance_m == pytest.approx(np.linalg.norm(tvec), rel=0.02)
    assert m.bearing_rad == pytest.approx(math.atan2(-tvec[0], tvec[2]), abs=math.radians(1.0))
    assert m.in_plane_rot_deg == 0.0
    assert m.marker_yaw_rad == pytest.approx(0.0, abs=math.radians(5.0))


def test_marker_left_has_positive_bearing_and_negative_center_error():
    m = detect(render(3, FACING, (-0.2, 0.0, 1.0)))[0]
    assert m.bearing_rad > 0.0
    assert m.center_error_norm < 0.0


def test_in_plane_rotation_from_rendered_marker():
    for degrees in (90, 180, 270):
        # rotate the marker about the camera axis (counter-clockwise as seen)
        rot_cam = cv2.Rodrigues(np.array([0.0, 0.0, -math.radians(degrees)]))[0]
        facing = cv2.Rodrigues(np.array(FACING))[0]
        rvec = cv2.Rodrigues(rot_cam @ facing)[0].reshape(3)
        m = detect(render(5, rvec, (0.0, 0.0, 0.9)))[0]
        assert m.in_plane_rot_deg == degrees


def test_small_markers_discarded():
    assert detect(render(1, FACING, (0.0, 0.0, 8.0))) == []   # ~17 px side: < 400 px^2


def test_pure_helpers():
    assert bearing_from_tvec((0.0, 0.0, 1.0)) == 0.0
    assert bearing_from_tvec((-1.0, 0.0, 1.0)) == pytest.approx(math.pi / 4)
    corners = np.array([(600, 10), (640, 10), (640, 50), (600, 50)], float)
    assert center_error(corners, 640) == pytest.approx((620 - 320) / 320)
    upright = np.array([(0, 0), (10, 0), (10, 10), (0, 10)], float)
    assert in_plane_rotation_deg(upright) == 0.0
    upside_down = upright[[2, 3, 0, 1]]
    assert in_plane_rotation_deg(upside_down) == 180.0
    assert marker_yaw_from_rvec(np.array(FACING)) == pytest.approx(0.0, abs=1e-9)


def meas(marker_id, distance, bearing):
    return Measurement(marker_id, distance, bearing, 0.0, 0.0, 0.0, 1000.0,
                       np.zeros((4, 2)), np.zeros(3), np.zeros(3))


def test_tracker_ema_and_same_id_separation():
    tracker = DistanceTracker(alpha=0.5, gate_rad=0.2, max_age_s=0.5)
    assert tracker.update([meas(0, 1.0, 0.3), meas(0, 3.0, -0.3)], 0.0) == [1.0, 3.0]
    # two markers with id 0 keep separate filters
    assert tracker.update([meas(0, 2.0, 0.31), meas(0, 4.0, -0.29)], 0.03) == [1.5, 3.5]
    # a track not seen for max_age_s starts over
    assert tracker.update([meas(0, 2.0, 0.3)], 1.0) == [2.0]
