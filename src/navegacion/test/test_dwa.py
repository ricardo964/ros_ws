"""DWA local planner on a simulated robot."""

import math

from navegacion.dwa import DWAConfig, DWAFollower
from navegacion.follower import FollowerConfig, Pose
from navegacion.grid import CostField, OccupancyGrid2D


def field(grid):
    distance = grid.distance_field(0.3)
    return CostField(grid, grid.cost_map(0.12, 0.25, distance), distance)


def simulate(follower, pose, cost_field=None, steps=1500, dt=0.05):
    closest = math.inf
    for _ in range(steps):
        command = follower.command(pose, cost_field)
        if command is None:
            return pose, True, closest
        v, w = command
        pose = Pose(pose.x + v * math.cos(pose.theta) * dt,
                    pose.y + v * math.sin(pose.theta) * dt, pose.theta + w * dt)
        if cost_field is not None:
            closest = min(closest, float(cost_field.distance_at(pose.x, pose.y)))
    return pose, False, closest


def test_follows_a_straight_path_to_the_end():
    follower = DWAFollower(FollowerConfig(), DWAConfig())
    follower.set_path([(x * 0.05, 0.0) for x in range(30)])
    pose, done, _ = simulate(follower, Pose(0.0, 0.0, 0.0))
    assert done and math.hypot(pose.x - 1.45, pose.y) <= 0.05


def test_blocked_when_every_arc_collides():
    grid = OccupancyGrid2D(40, 40, 0.05, -1.0, -1.0)
    for k in range(-10, 11):
        grid.set_occupied(0.1, k * 0.05)            # wall right in front
    follower = DWAFollower(FollowerConfig(), DWAConfig())
    follower.set_path([(x * 0.05, 0.0) for x in range(20)])
    v, _ = follower.command(Pose(0.0, 0.0, 0.0), field(grid))
    assert v == 0.0 and follower.blocked
