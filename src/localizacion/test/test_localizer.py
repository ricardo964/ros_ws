"""VisualLocalizer end to end on rendered images of a textured room, with drifting odometry.

The robot drives a loop: forward, turn 180°, back, turn 180°, and forward again over the start.
The odometry drifts like the real one (commanded speed 10 % off, slowly drifting heading). The
localizer maps the start with the first keyframes, and when the robot comes back it recognizes
them and pulls the corrected pose back towards the truth.
"""

import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(__file__))
import sim  # noqa: E402

from localizacion.geometry import camera_extrinsic, camera_pose, se2_compose  # noqa: E402
from localizacion.localizer import LocalizerConfig, VisualLocalizer, match_descriptors  # noqa: E402

DT = 0.2                     # 5 Hz, the node's default processing rate
T_BASE_CAM = camera_extrinsic(0.08, 0.0, 0.15)


def loop_trajectory():
    """True (v, w) commands of the loop, one per frame."""
    v, w = 0.2, 1.0
    forward = [(v, 0.0)] * 25                       # 1.0 m
    turn = [(0.0, w)] * round(math.pi / (w * DT))   # ~180°
    return forward + turn + forward + turn + [(v, 0.0)] * 10


def run(scale_error=0.0, yaw_drift=0.0, config=None):
    """Drive the loop; returns (truth, odometry, localizer results) per frame."""
    room = sim.Room()
    localizer = VisualLocalizer(T_BASE_CAM, sim.K, sim.D, config or LocalizerConfig(
        vocabulary_training_keyframes=8, vocabulary_size=200))
    truth = (-0.6, 0.0, 0.0)
    odom = truth
    history = []
    for v, w in loop_trajectory():
        image = room.render(camera_pose(truth, T_BASE_CAM))
        result = localizer.process(image, odom)
        history.append((truth, odom, result))
        truth = se2_compose(truth, (v * DT, 0.0, w * DT))
        odom = se2_compose(odom, ((1.0 + scale_error) * v * DT, 0.0, (w + yaw_drift) * DT))
    return history, localizer


def position_error(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def test_match_descriptors_one_to_one():
    rng = np.random.default_rng(0)
    train = rng.integers(0, 256, (50, 32), dtype=np.uint8)
    query = np.vstack([train[:10], train[:5]])       # duplicates compete for the same point
    q, t = match_descriptors(query, train)
    assert len(set(t)) == len(t) == 10
    assert all(query[i].tobytes() == train[j].tobytes() for i, j in zip(q, t))
    assert len(match_descriptors(np.zeros((0, 32), np.uint8), train)[0]) == 0


def test_perfect_odometry_stays_on_the_truth():
    history, localizer = run()
    assert len(localizer.map_points) > 200
    assert localizer.vocabulary is not None and len(localizer.database) == len(localizer.keyframes)
    localized = sum(result.localized for _, _, result in history)
    assert localized > 0.5 * len(history)
    for truth, _, result in history:
        assert position_error(result.pose, truth) < 0.05   # measured worst: 2-4 cm


def test_corrects_drifting_odometry_when_coming_back():
    history, _ = run(scale_error=0.10, yaw_drift=0.03)
    back_at_start = len(loop_trajectory()) - 10   # end of the second turn, before re-seeing
    truth, odom, result = history[back_at_start - 1]
    before = position_error(result.pose, truth)
    assert before > 0.15                          # drifted while exploring (unmapped places)

    truth, odom, result = history[-1]             # after driving again over the start
    after = position_error(result.pose, truth)
    assert any(r.localized for _, _, r in history[back_at_start:])   # recognized the start
    assert after < 0.06
    assert after < 0.3 * before                   # the loop closure removed most of the drift
    assert after < position_error(odom, truth)


def test_bad_pose_is_rejected():
    """A camera pose off the floor (implausible) must not move the correction."""
    _, localizer = run()
    before = localizer.correction
    room = sim.Room()
    lifted = camera_extrinsic(0.08, 0.0, 0.60)   # camera 45 cm higher than the robot's
    image = room.render(camera_pose((-0.6, 0.0, 0.0), lifted))
    result = localizer.process(image, (-0.6, 0.0, 0.0))
    assert not result.localized
    assert localizer.correction == before


def test_requires_camera_intrinsics():
    localizer = VisualLocalizer(T_BASE_CAM)
    with pytest.raises(RuntimeError):
        localizer.process(np.zeros((360, 640), np.uint8), (0.0, 0.0, 0.0))
