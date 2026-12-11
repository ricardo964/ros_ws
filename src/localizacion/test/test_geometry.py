"""Tests for localizacion.geometry, plus sanity tests of the synthetic camera in sim.py."""

import math
import os
import sys

import cv2
import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import sim  # noqa: E402
from localizacion import geometry  # noqa: E402

EXT = geometry.camera_extrinsic(0.08, 0.0, 0.15)


def angle_diff(a, b):
    return abs(geometry.normalize_angle(a - b))


@pytest.fixture(scope='module')
def room():
    return sim.Room()


def visible(points, t_world_cam, margin=5):
    """Pixels, depths and a mask of the points that are inside the image and in front."""
    pix, depth = geometry.project(points, t_world_cam, sim.K, sim.D)
    ok = ((depth > 0.1) & (pix[:, 0] > margin) & (pix[:, 0] < sim.WIDTH - margin)
          & (pix[:, 1] > margin) & (pix[:, 1] < sim.HEIGHT - margin))
    return pix, depth, ok


# --- SE2 -----------------------------------------------------------------------------------

POSES = [(0.0, 0.0, 0.0), (1.0, -2.0, 0.5), (-0.3, 0.7, 3.0), (2.5, 1.5, -2.8)]


@pytest.mark.parametrize('pose', POSES)
def test_se2_compose_with_inverse_is_identity(pose):
    for c in (geometry.se2_compose(pose, geometry.se2_inverse(pose)),
              geometry.se2_compose(geometry.se2_inverse(pose), pose)):
        assert c[:2] == pytest.approx((0.0, 0.0), abs=1e-12)
        assert angle_diff(c[2], 0.0) < 1e-12


def test_se2_compose_associative_and_known_value():
    a, b, c = POSES[1], POSES[2], POSES[3]
    left = geometry.se2_compose(geometry.se2_compose(a, b), c)
    right = geometry.se2_compose(a, geometry.se2_compose(b, c))
    assert left[:2] == pytest.approx(right[:2], abs=1e-12)
    assert angle_diff(left[2], right[2]) < 1e-12
    # robot at (1, 0) facing +y, moving 1 m forward ends at (1, 1)
    assert geometry.se2_compose((1.0, 0.0, math.pi / 2), (1.0, 0.0, 0.0))[:2] == \
        pytest.approx((1.0, 1.0))


def test_se2_interpolate():
    a, b = (0.0, 1.0, 3.0), (2.0, -1.0, -3.0)
    assert geometry.se2_interpolate(a, b, 0.0) == pytest.approx(a)
    end = geometry.se2_interpolate(a, b, 1.0)
    assert end[:2] == pytest.approx(b[:2]) and angle_diff(end[2], b[2]) < 1e-12
    mid = geometry.se2_interpolate(a, b, 0.5)
    assert mid[:2] == pytest.approx((1.0, 0.0))
    assert angle_diff(mid[2], math.pi) < 1e-9          # shortest way goes through pi, not 0
    assert -math.pi <= mid[2] < math.pi


# --- camera extrinsic and poses -------------------------------------------------------------

def test_camera_extrinsic_axes():
    r = geometry.camera_extrinsic(0.0, 0.0, 0.0)[:3, :3]
    assert r[:, 2] == pytest.approx([1, 0, 0])     # optical z -> robot +x
    assert r[:, 0] == pytest.approx([0, -1, 0])    # optical x -> robot -y
    assert r[:, 1] == pytest.approx([0, 0, -1])    # optical y -> robot -z
    assert EXT[:3, 3] == pytest.approx([0.08, 0.0, 0.15])
    # a camera yawed 90 deg left looks along robot +y
    assert geometry.camera_extrinsic(0, 0, 0, yaw=math.pi / 2)[:3, 2] == pytest.approx([0, 1, 0])


@pytest.mark.parametrize('pose', POSES)
@pytest.mark.parametrize('ext', [EXT, geometry.camera_extrinsic(0.05, -0.02, 0.2, 0.0, 0.2, 0.1)])
def test_camera_pose_round_trip(pose, ext):
    t_world_cam = geometry.camera_pose(pose, ext)
    recovered, z, tilt = geometry.robot_pose_from_camera(t_world_cam, ext)
    assert recovered[:2] == pytest.approx(pose[:2], abs=1e-9)
    assert angle_diff(recovered[2], pose[2]) < 1e-9
    assert abs(z) < 1e-9 and abs(tilt) < 1e-6


def test_project_principal_point():
    t_world_cam = geometry.camera_pose((0.0, 0.0, 0.0), EXT)
    pix, depth = geometry.project([[2.08, 0.0, 0.15], [2.08, -0.5, 0.15]], t_world_cam,
                                  sim.K, sim.D)
    assert pix[0] == pytest.approx(sim.K[:2, 2])
    assert depth[0] == pytest.approx(2.0)
    assert pix[1, 0] > sim.K[0, 2]                 # a point to the right (-y) is right in the image


# --- triangulation ---------------------------------------------------------------------------

@pytest.mark.parametrize('pose2, tol', [((0.0, -0.2, 0.0), 0.02), ((0.15, 0.1, 0.15), 0.03)])
def test_triangulate_wall_points(room, pose2, tol):
    rng = np.random.default_rng(1)
    t1, t2 = geometry.camera_pose((0.0, 0.0, 0.0), EXT), geometry.camera_pose(pose2, EXT)
    points = room.wall_points(3000, seed=2)
    pix1, _, ok1 = visible(points, t1)
    pix2, _, ok2 = visible(points, t2)
    keep = ok1 & ok2
    assert keep.sum() > 100
    points, pix1, pix2 = points[keep], pix1[keep], pix2[keep]
    pix1 = pix1 + rng.normal(0.0, 0.3, pix1.shape)
    pix2 = pix2 + rng.normal(0.0, 0.3, pix2.shape)
    est, valid = geometry.triangulate(pix1, pix2, t1, t2, sim.K, sim.D)
    assert valid.mean() > 0.8
    err = np.linalg.norm(est[valid] - points[valid], axis=1)
    assert np.percentile(err, 95) < tol and np.median(err) < tol / 2


def test_triangulate_rejects_low_parallax_and_behind():
    t1 = geometry.camera_pose((0.0, 0.0, 0.0), EXT)
    t2 = geometry.camera_pose((0.1, 0.0, 0.0), EXT)        # pure forward motion
    ahead = np.array([[1.5, 0.01, 0.16], [1.5, -0.02, 0.14], [3.0, 0.03, 0.15]])
    behind = np.array([[-1.5, 0.3, 0.2], [-1.0, -0.2, 0.1]])
    side = np.array([[1.0, 0.6, 0.15]])                    # enough parallax: accepted
    pts = np.vstack((ahead, behind, side))
    pix1, _ = geometry.project(pts, t1, sim.K, sim.D)
    pix2, _ = geometry.project(pts, t2, sim.K, sim.D)
    est, valid = geometry.triangulate(pix1, pix2, t1, t2, sim.K, sim.D)
    assert valid.tolist() == [False] * 5 + [True]
    assert est[-1] == pytest.approx(side[0], abs=1e-6)
    assert geometry.triangulate(np.zeros((0, 2)), np.zeros((0, 2)), t1, t2, sim.K, sim.D)[0].shape \
        == (0, 3)


# --- PnP -------------------------------------------------------------------------------------

@pytest.mark.parametrize('pose', [(0.2, -0.3, 0.6), (-0.4, 0.5, 2.5), (0.0, 0.0, 0.0)])
def test_estimate_camera_pose_with_outliers(room, pose):
    rng = np.random.default_rng(3)
    t_world_cam = geometry.camera_pose(pose, EXT)
    points = room.wall_points(4000, seed=4)
    pix, _, ok = visible(points, t_world_cam)
    points, pix = points[ok][:100], pix[ok][:100]
    assert len(points) == 100
    pix = pix + rng.normal(0.0, 0.5, pix.shape)
    outliers = rng.choice(100, 30, replace=False)
    pix[outliers] = rng.uniform((0, 0), (sim.WIDTH, sim.HEIGHT), (30, 2))
    t_est, inliers = geometry.estimate_camera_pose(points, pix, sim.K, sim.D)
    assert t_est is not None
    est, z, tilt = geometry.robot_pose_from_camera(t_est, EXT)
    assert math.dist(est[:2], pose[:2]) < 0.01
    assert angle_diff(est[2], pose[2]) < math.radians(0.5)
    assert abs(z) < 0.02 and tilt < math.radians(1.0)
    assert len(np.intersect1d(inliers, outliers)) <= 3 and len(inliers) >= 65


def test_estimate_camera_pose_too_few_points(room):
    t_world_cam = geometry.camera_pose((0.0, 0.0, 0.0), EXT)
    points = room.wall_points(2000, seed=5)
    pix, _, ok = visible(points, t_world_cam)
    t_est, inliers = geometry.estimate_camera_pose(points[ok][:8], pix[ok][:8], sim.K, sim.D)
    assert t_est is None and len(inliers) == 0


# --- synthetic renderer ------------------------------------------------------------------------

def orb_features(image):
    orb = cv2.ORB_create(500, scoreType=cv2.ORB_FAST_SCORE)
    return orb.detectAndCompute(image, None)


def match(des1, des2, max_distance=40):
    matches = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True).match(des1, des2)
    return [m for m in matches if m.distance < max_distance]


def test_render_basic(room):
    a = room.render(geometry.camera_pose((0.0, 0.0, 0.0), EXT))
    b = room.render(geometry.camera_pose((0.0, 0.0, math.pi / 2), EXT))
    assert a.shape == (sim.HEIGHT, sim.WIDTH) and a.dtype == np.uint8
    assert a.std() > 20 and b.std() > 20
    assert np.abs(a.astype(int) - b.astype(int)).mean() > 15     # facing +x vs +y differ
    # floor (bottom rows, below the wall base) is flat: no features there
    assert a[-40:].std() < 1.0
    kps, _ = orb_features(a)
    assert len(kps) > 200


def test_render_turn_left_moves_content_right(room):
    a = room.render(geometry.camera_pose((0.0, 0.0, 0.0), EXT)).astype(np.float32)
    b = room.render(geometry.camera_pose((0.0, 0.0, 0.05), EXT)).astype(np.float32)
    (dx, dy), _ = cv2.phaseCorrelate(a, b)
    expected = sim.K[0, 0] * math.tan(0.05)                    # ~36 px
    assert dx == pytest.approx(expected, rel=0.2) and abs(dy) < 3


def test_render_matches_are_geometrically_consistent(room):
    """ORB matches between views 0.1 m apart triangulate onto the walls: the renderer and
    geometry.py agree on conventions (no mirroring, right intrinsics and extrinsics)."""
    p1, p2 = (0.0, 0.0, 0.2), (0.05, 0.087, 0.25)
    t1, t2 = geometry.camera_pose(p1, EXT), geometry.camera_pose(p2, EXT)
    k1, d1 = orb_features(room.render(t1))
    k2, d2 = orb_features(room.render(t2))
    matches = match(d1, d2)
    assert len(matches) > 50
    pix1 = np.array([k1[m.queryIdx].pt for m in matches])
    pix2 = np.array([k2[m.trainIdx].pt for m in matches])
    pts, valid = geometry.triangulate(pix1, pix2, t1, t2, sim.K, sim.D)
    assert valid.sum() > 40
    wall_dist = np.abs(np.max(np.abs(pts[valid, :2]), axis=1) - room.half_size)
    assert np.median(wall_dist) < 0.03 and np.mean(wall_dist < 0.06) > 0.85
    assert np.all((pts[valid, 2] > -0.05) & (pts[valid, 2] < room.height + 0.05))
