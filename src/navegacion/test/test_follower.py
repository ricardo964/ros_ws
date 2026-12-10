"""Pure pursuit and turning in place, on a simulated differential-drive robot."""

import math

import pytest

from navegacion.follower import FollowerConfig, PathFollower, Pose, to_robot_frame, turn_in_place


def simulate(follower, pose, steps=2000, dt=0.05):
    for _ in range(steps):
        command = follower.command(pose)
        if command is None:
            return pose, True
        v, w = command
        pose = Pose(pose.x + v * math.cos(pose.theta) * dt,
                    pose.y + v * math.sin(pose.theta) * dt,
                    pose.theta + w * dt)
    return pose, False


def test_to_robot_frame():
    assert to_robot_frame(Pose(1.0, 1.0, math.pi / 2), 1.0, 2.0) == pytest.approx((1.0, 0.0))


def test_turn_in_place_limits():
    cfg = FollowerConfig()
    assert turn_in_place(10.0, cfg) == cfg.max_angular
    assert turn_in_place(0.01, cfg) == cfg.min_angular       # deadband
    assert turn_in_place(0.0, cfg) == 0.0


def test_follows_an_l_shaped_path():
    follower = PathFollower(FollowerConfig())
    path = [(x * 0.05, 0.0) for x in range(21)] + [(1.0, y * 0.05) for y in range(1, 21)]
    follower.set_path(path)
    pose, done = simulate(follower, Pose(0.0, 0.0, 0.0))
    assert done
    assert math.hypot(pose.x - 1.0, pose.y - 1.0) <= 0.05


def test_turns_in_place_when_the_path_is_behind():
    follower = PathFollower(FollowerConfig())
    follower.set_path([(0.0, 0.0), (-0.5, 0.0)])
    v, w = follower.command(Pose(0.0, 0.0, 0.0))
    assert v == 0.0 and abs(w) > 0.0


def test_slows_down_near_the_goal_but_not_to_zero():
    cfg = FollowerConfig()
    follower = PathFollower(cfg)
    follower.set_path([(0.0, 0.0), (0.1, 0.0)])
    v, _ = follower.command(Pose(0.0, 0.0, 0.0))
    assert cfg.min_linear <= v < cfg.max_linear
