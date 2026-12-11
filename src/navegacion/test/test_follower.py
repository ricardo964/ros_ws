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


# --- regulated pure pursuit and collision check ------------------------------------------

from navegacion.follower import arc_collides, arc_poses  # noqa: E402
from navegacion.grid import CostField, OccupancyGrid2D  # noqa: E402


def field_with_obstacle(x, y, radius=0.12):
    grid = OccupancyGrid2D(60, 60, 0.05, -1.5, -1.5)
    grid.set_occupied(x, y)
    distance = grid.distance_field(0.3)
    return CostField(grid, grid.cost_map(radius, 0.25, distance), distance)


def test_adaptive_lookahead():
    follower = PathFollower(FollowerConfig(lookahead=0.2, max_lookahead=0.5, lookahead_time=2.0))
    assert follower.lookahead_distance(0.0) == 0.2
    assert follower.lookahead_distance(0.2) == pytest.approx(0.4)
    assert follower.lookahead_distance(1.0) == 0.5


def test_slows_down_on_tight_curves():
    cfg = FollowerConfig(regulated_min_radius=0.5, slowdown_distance=0.01)
    follower = PathFollower(cfg)
    follower.set_path([(0.0, 0.0), (0.2, 0.15), (0.3, 0.3), (1.0, 1.0)])
    v_tight, _ = follower.command(Pose(0.0, 0.0, 0.0), speed=0.0)
    follower.set_path([(x * 0.05, 0.0) for x in range(40)])
    v_straight, _ = follower.command(Pose(0.0, 0.0, 0.0), speed=0.0)
    assert v_tight < v_straight == cfg.max_linear


def test_slows_down_near_obstacles():
    cfg = FollowerConfig(slowdown_distance=0.01)
    follower = PathFollower(cfg)
    follower.set_path([(x * 0.05, 0.0) for x in range(40)])
    far, _ = follower.command(Pose(0.0, 0.0, 0.0), field_with_obstacle(1.0, 1.0))
    near, _ = follower.command(Pose(0.0, 0.0, 0.0), field_with_obstacle(0.0, 0.18))
    assert near < far == cfg.max_linear


def test_arc_poses():
    xs, ys = arc_poses(Pose(0.0, 0.0, 0.0), 0.2, 0.0, 0.1, 0.05)
    assert xs.tolist() == pytest.approx([0.05, 0.1]) and ys.tolist() == pytest.approx([0, 0])
    xs, ys = arc_poses(Pose(0.0, 0.0, 0.0), 0.1, 0.1, math.pi, math.pi / 2)  # r = 1 m
    assert (xs[-1], ys[-1]) == pytest.approx((0.0, 2.0), abs=1e-9)
    xs, _ = arc_poses(Pose(0.0, 0.0, 0.0), -0.1, 0.0, 0.1, 0.05)               # backwards
    assert xs[-1] == pytest.approx(-0.1)


def test_collision_check_stops_before_an_obstacle():
    field = field_with_obstacle(0.3, 0.0)
    assert arc_collides(field, Pose(0.0, 0.0, 0.0), 0.2, 0.0, 0.2, 0.12)
    assert not arc_collides(field, Pose(0.0, 0.0, 0.0), 0.2, 0.0, 0.1, 0.12)
    assert not arc_collides(field, Pose(0.0, 0.0, math.pi), 0.2, 0.0, 0.5, 0.12)
    follower = PathFollower(FollowerConfig())
    follower.set_path([(x * 0.05, 0.0) for x in range(20)])    # straight through it
    v, w = follower.command(Pose(0.1, 0.0, 0.0), field)
    assert (v, w) == (0.0, 0.0) and follower.blocked


def test_collision_check_lets_the_robot_move_away_when_too_close():
    field = field_with_obstacle(0.1, 0.0)                       # 10 cm: inside the body
    assert arc_collides(field, Pose(0.0, 0.0, 0.0), 0.1, 0.0, 0.1, 0.12)
    assert not arc_collides(field, Pose(0.0, 0.0, math.pi), 0.1, 0.0, 0.2, 0.12)


def test_progress_does_not_jump_along_a_u_turn():
    follower = PathFollower(FollowerConfig(max_lookahead=0.3))
    out = [(x * 0.05, 0.0) for x in range(40)]                  # 2 m out ...
    back = [(2.0 - x * 0.05, 0.3) for x in range(40)]           # ... and back 30 cm aside
    follower.set_path(out + back)
    follower.lookahead_point(Pose(0.0, 0.25, 0.0))              # the robot is near "back"
    assert follower.index < 40
