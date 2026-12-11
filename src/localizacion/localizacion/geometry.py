"""Geometry for monocular localization: planar poses, camera poses, triangulation and PnP
(numpy + OpenCV, no ROS, so it is unit-tested).

Frames and conventions:
  - Planar robot poses are (x, y, theta) tuples (REP 103: x forward, y left, theta CCW).
  - T_a_b is a 4x4 homogeneous transform that maps points in frame b to frame a
    (so T_world_cam holds the camera pose in the world).
  - The camera uses the optical convention (z forward, x right, y down). The camera mount is
    given as camera_link in base_link (x forward, y left, z up + roll, pitch, yaw), and the
    fixed optical rotation is applied here.
"""

import math

import cv2
import numpy as np

# camera_link (x forward, y left, z up) <- camera_optical_link (z forward, x right, y down)
R_LINK_OPTICAL = np.array([[0.0, 0.0, 1.0],
                           [-1.0, 0.0, 0.0],
                           [0.0, -1.0, 0.0]])


# --- planar poses (SE2) ----------------------------------------------------------------------

def normalize_angle(angle: float) -> float:
    """Wrap an angle to [-pi, pi)."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def se2_compose(a, b):
    """a ∘ b: pose b expressed in a's frame, then a applied (e.g. map->odom ∘ odom->base)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], normalize_angle(a[2] + b[2]))


def se2_inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], normalize_angle(-a[2]))


def se2_interpolate(a, b, fraction: float):
    """Move pose a towards b by `fraction` (0 = a, 1 = b), angle along the shortest way."""
    return (a[0] + fraction * (b[0] - a[0]),
            a[1] + fraction * (b[1] - a[1]),
            normalize_angle(a[2] + fraction * normalize_angle(b[2] - a[2])))


# --- 3D transforms -----------------------------------------------------------------------------

def rotation_rpy(roll: float, pitch: float, yaw: float):
    """Rotation matrix for roll (x), pitch (y), yaw (z), applied as Rz @ Ry @ Rx."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def transform(rotation, translation):
    t = np.eye(4)
    t[:3, :3] = rotation
    t[:3, 3] = translation
    return t


def invert(t):
    r = t[:3, :3]
    return transform(r.T, -r.T @ t[:3, 3])


def camera_extrinsic(x, y, z, roll=0.0, pitch=0.0, yaw=0.0):
    """T_base_cam (optical frame) from the camera_link pose in base_link."""
    return transform(rotation_rpy(roll, pitch, yaw) @ R_LINK_OPTICAL, (x, y, z))


def planar_to_matrix(pose):
    """(x, y, theta) -> T_world_base (robot on the ground plane)."""
    return transform(rotation_rpy(0.0, 0.0, pose[2]), (pose[0], pose[1], 0.0))


def camera_pose(robot_pose, t_base_cam):
    """T_world_cam for a planar robot pose and the camera extrinsic."""
    return planar_to_matrix(robot_pose) @ t_base_cam


def robot_pose_from_camera(t_world_cam, t_base_cam):
    """T_world_cam -> (planar robot pose, robot height z, tilt in rad).

    Height and tilt should be ~0 for a robot on flat ground: they are used to reject wrong
    PnP solutions.
    """
    t_world_base = t_world_cam @ invert(t_base_cam)
    r = t_world_base[:3, :3]
    theta = math.atan2(r[1, 0], r[0, 0])
    tilt = math.acos(max(-1.0, min(1.0, r[2, 2])))  # angle between robot z and world z
    return ((float(t_world_base[0, 3]), float(t_world_base[1, 3]), normalize_angle(theta)),
            float(t_world_base[2, 3]), tilt)


# --- triangulation and PnP -----------------------------------------------------------------------

def undistort(points, k, d):
    """Pixel points (N x 2) -> normalized image coordinates (N x 2), distortion removed."""
    if len(points) == 0:
        return np.zeros((0, 2))
    return cv2.undistortPoints(np.asarray(points, np.float64).reshape(-1, 1, 2), k, d).reshape(-1, 2)


def project(points_world, t_world_cam, k, d):
    """World points (N x 3) -> pixels (N x 2) and depth (N) in the camera."""
    t_cam_world = invert(t_world_cam)
    cam = (t_cam_world[:3, :3] @ np.asarray(points_world, np.float64).T).T + t_cam_world[:3, 3]
    rvec, _ = cv2.Rodrigues(t_cam_world[:3, :3])
    pixels, _ = cv2.projectPoints(np.asarray(points_world, np.float64).reshape(-1, 1, 3),
                                  rvec, t_cam_world[:3, 3], k, d)
    return pixels.reshape(-1, 2), cam[:, 2]


def triangulate(pixels1, pixels2, t_world_cam1, t_world_cam2, k, d,
                max_reprojection_px=2.0, min_parallax_deg=1.0, max_depth=8.0):
    """Triangulate matched pixels seen from two known camera poses.

    Returns (points N x 3 in the world, valid mask N). A point is valid if it is in front of
    both cameras (and closer than max_depth), reprojects within max_reprojection_px in both
    images, and the two rays meet at more than min_parallax_deg (small angles give a very
    uncertain depth: e.g. points straight ahead while driving forward).
    """
    n = len(pixels1)
    if n == 0:
        return np.zeros((0, 3)), np.zeros(0, bool)
    p1 = invert(t_world_cam1)[:3, :]   # normalized projection matrices [R | t]
    p2 = invert(t_world_cam2)[:3, :]
    x1, x2 = undistort(pixels1, k, d), undistort(pixels2, k, d)
    homogeneous = cv2.triangulatePoints(p1, p2, x1.T, x2.T)
    w = homogeneous[3]
    valid = np.abs(w) > 1e-12
    points = np.zeros((n, 3))
    points[valid] = (homogeneous[:3, valid] / w[valid]).T

    pix1, depth1 = project(points, t_world_cam1, k, d)
    pix2, depth2 = project(points, t_world_cam2, k, d)
    error1 = np.linalg.norm(pix1 - np.asarray(pixels1), axis=1)
    error2 = np.linalg.norm(pix2 - np.asarray(pixels2), axis=1)
    ray1 = points - t_world_cam1[:3, 3]
    ray2 = points - t_world_cam2[:3, 3]
    cos_parallax = np.sum(ray1 * ray2, axis=1) / np.maximum(
        np.linalg.norm(ray1, axis=1) * np.linalg.norm(ray2, axis=1), 1e-12)
    valid &= (depth1 > 0.05) & (depth2 > 0.05) & (depth1 < max_depth) & (depth2 < max_depth)
    valid &= (error1 < max_reprojection_px) & (error2 < max_reprojection_px)
    valid &= cos_parallax < math.cos(math.radians(min_parallax_deg))
    return points, valid


def estimate_camera_pose(points_world, pixels, k, d, max_reprojection_px=3.0, min_inliers=12):
    """Camera pose from 3D-2D correspondences: PnP with RANSAC, refined on the inliers.

    Returns (T_world_cam, inlier indices) or (None, []) if fewer than min_inliers agree.
    """
    if len(points_world) < max(min_inliers, 4):
        return None, np.zeros(0, int)
    ok, rvec, tvec, inliers = cv2.solvePnPRansac(
        np.asarray(points_world, np.float64).reshape(-1, 1, 3),
        np.asarray(pixels, np.float64).reshape(-1, 1, 2), k, d,
        iterationsCount=200, reprojectionError=max_reprojection_px, confidence=0.999,
        flags=cv2.SOLVEPNP_EPNP)
    if not ok or inliers is None or len(inliers) < min_inliers:
        return None, np.zeros(0, int)
    inliers = inliers.ravel()
    rvec, tvec = cv2.solvePnPRefineLM(
        np.asarray(points_world, np.float64)[inliers].reshape(-1, 1, 3),
        np.asarray(pixels, np.float64)[inliers].reshape(-1, 1, 2), k, d, rvec, tvec)
    r, _ = cv2.Rodrigues(rvec)
    return invert(transform(r, tvec.ravel())), inliers
