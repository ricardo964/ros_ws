"""Recovery behaviours, frontiers and the planner worker."""

import math
import threading
import time

import numpy as np
import pytest

from navegacion.exploration import choose_frontier, frontier_clusters
from navegacion.follower import Pose
from navegacion.grid import CostField, OccupancyGrid2D
from navegacion.planner_worker import PlannerWorker
from navegacion.recovery import Recovery, RecoveryConfig


def run(recovery, pose, field=None, grid=None, dt=0.05, steps=1000):
    now = 0.0
    for _ in range(steps):
        command = recovery.step(pose, now, field, grid)
        if command is None:
            return pose, now
        v, w = command
        pose = Pose(pose.x + v * math.cos(pose.theta) * dt,
                    pose.y + v * math.sin(pose.theta) * dt, pose.theta + w * dt)
        now += dt
    raise AssertionError("recovery never ended")


def test_backup_drives_back_the_distance():
    cfg = RecoveryConfig(backup_distance=0.15)
    pose, _ = run(Recovery("backup", cfg, Pose(0, 0, 0), 0.0, 0.12), Pose(0, 0, 0))
    assert -0.2 < pose.x <= -0.15


def test_backup_stops_at_a_mapped_obstacle_behind():
    grid = OccupancyGrid2D(40, 40, 0.05, -1.0, -1.0)
    grid.set_occupied(-0.2, 0.0)
    distance = grid.distance_field(0.3)
    field = CostField(grid, grid.cost_map(0.12, 0.25, distance), distance)
    pose, _ = run(Recovery("backup", RecoveryConfig(backup_distance=0.5), Pose(0, 0, 0), 0.0,
                           0.12), Pose(0, 0, 0), field)
    assert pose.x > -0.1


def test_spin_turns_a_full_circle():
    pose, t = run(Recovery("spin", RecoveryConfig(spin_speed=1.0), Pose(0, 0, 0), 0.0, 0.12),
                  Pose(0, 0, 0))
    assert t == pytest.approx(2 * math.pi, abs=0.1)


def test_clear_forgets_weak_obstacles_and_waits():
    grid = OccupancyGrid2D(40, 40, 0.05, -1.0, -1.0)
    grid.update_range(0.0, 0.01, 0.0, 0.5, 0.0, 1.0)
    _, t = run(Recovery("clear", RecoveryConfig(wait_time=1.0), Pose(0, 0, 0), 0.0, 0.12),
               Pose(0, 0, 0), grid=grid)
    assert not grid.occupied_mask().any() and t == pytest.approx(1.0, abs=0.06)


def test_unknown_behaviour():
    with pytest.raises(ValueError):
        Recovery("dance", RecoveryConfig(), Pose(0, 0, 0), 0.0, 0.12)


def test_timeout():
    recovery = Recovery("spin", RecoveryConfig(timeout=1.0), Pose(0, 0, 0), 0.0, 0.12)
    assert recovery.step(Pose(0, 0, 0), 2.0) is None


def test_frontier_clusters_and_choice():
    mask = np.zeros((20, 20), bool)
    mask[5, 2:10] = True          # cluster of 8
    mask[15, 15] = True           # single cell: noise
    clusters = frontier_clusters(mask, min_size=3)
    assert len(clusters) == 1 and len(clusters[0]) == 8
    cost = [0] * 400
    assert choose_frontier(clusters, cost, 20, (2, 0)) == (2, 5)
    assert choose_frontier(clusters, cost, 20, (2, 0), blacklist=[(4, 5)]) == (9, 5)
    assert choose_frontier([], cost, 20, (2, 0)) is None


def test_worker_synchronous_and_background():
    sync = PlannerWorker(lambda r: {"token": r["token"], "value": r["x"] * 2}, background=False)
    sync.request({"token": 1, "x": 3})
    assert sync.poll()["value"] == 6 and sync.poll() is None

    gate = threading.Event()

    def slow(request):
        gate.wait(2.0)
        return {"token": request["token"]}

    worker = PlannerWorker(slow)
    worker.request({"token": 1})
    time.sleep(0.05)
    worker.request({"token": 2})
    worker.request({"token": 3})       # replaces 2: only the latest is kept
    assert worker.busy()
    gate.set()
    assert worker.wait_idle()
    assert worker.poll()["token"] == 3
    worker.stop()


def test_worker_survives_a_planner_exception():
    worker = PlannerWorker(lambda r: 1 / 0)
    worker.request({"token": 5})
    assert worker.wait_idle()
    result = worker.poll()
    assert result["token"] == 5 and "ZeroDivisionError" in result["error"]
    worker.stop()
