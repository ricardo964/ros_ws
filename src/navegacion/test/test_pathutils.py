"""Goal snapping, line cells, smoothing and densifying."""

import math

from navegacion.astar import astar
from navegacion.grid import LETHAL, OccupancyGrid2D
from navegacion.pathutils import densify, line_cells, nearest_free, smooth


def test_nearest_free_moves_a_goal_off_an_obstacle():
    grid = OccupancyGrid2D(40, 40, 0.05, -1.0, -1.0)
    grid.set_occupied(0.0, 0.0)
    cost = grid.cost_map(0.12, 0.25)
    cell = grid.world_to_cell(0.0, 0.0)
    free = nearest_free(cost, 40, 40, cell, 10)
    assert cost[grid.index(*free)] < LETHAL
    assert math.hypot(free[0] - cell[0], free[1] - cell[1]) <= 4
    assert nearest_free(cost, 40, 40, cell, 1) is None          # too far for the radius
    assert nearest_free(cost, 40, 40, (5, 5), 1) == (5, 5)      # already free
    assert nearest_free(cost, 40, 40, (50, 5), 3) is None


def test_line_cells_is_connected_and_touches_corners():
    cells = line_cells((0, 0), (5, 2))
    assert cells[0] == (0, 0) and cells[-1] == (5, 2)
    for a, b in zip(cells, cells[1:]):
        assert abs(a[0] - b[0]) + abs(a[1] - b[1]) == 1        # 4-connected: no gaps
    assert {(1, 0), (0, 1)} <= set(line_cells((0, 0), (2, 2)))  # both sides of a corner
    assert line_cells((3, 3), (3, 3)) == [(3, 3)]


def test_smooth_shortens_a_zigzag_without_losing_clearance():
    grid = OccupancyGrid2D(60, 60, 0.05, 0.0, 0.0)
    for k in range(20):
        grid.set_occupied(1.5, k * 0.05)                         # wall from below
    cost = grid.cost_map(0.12, 0.25)
    path = astar(cost, 60, 60, (5, 5), (55, 10))
    smoothed = smooth(cost, 60, 60, path)
    assert smoothed[0] == path[0] and smoothed[-1] == path[-1]
    assert len(smoothed) < len(path) / 4
    worst = max(cost[j * 60 + i] for i, j in path)
    for a, b in zip(smoothed, smoothed[1:]):
        assert all(cost[j * 60 + i] <= worst for i, j in line_cells(a, b))


def test_densify():
    points = densify([(0.0, 0.0), (0.1, 0.0), (0.1, 0.1)], 0.05)
    assert points[0] == (0.0, 0.0) and points[-1] == (0.1, 0.1)
    assert len(points) == 5
    assert densify([(1.0, 1.0)], 0.05) == [(1.0, 1.0)]


def test_goal_on_a_wall_moves_to_the_robots_side():
    grid = OccupancyGrid2D(40, 40, 0.05, 0.0, 0.0)
    for k in range(40):
        grid.set_occupied(1.0, k * 0.05)                      # wall at x = 1 m
    cost = grid.cost_map(0.12, 0.25)
    wall = grid.world_to_cell(1.0, 1.0)
    left = nearest_free(cost, 40, 40, wall, 10, reachable_from=(2, 20))
    right = nearest_free(cost, 40, 40, wall, 10, reachable_from=(37, 20))
    assert left[0] < wall[0] < right[0]
