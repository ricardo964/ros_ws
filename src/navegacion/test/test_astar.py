"""A* on the inflated cost map."""

import math

import pytest

from navegacion.astar import astar, octile
from navegacion.grid import OccupancyGrid2D


def grid_with_wall(gap=False):
    """2 x 2 m grid with a vertical wall at x = 0.5 m from y = -0.6 to 0.6 m."""
    grid = OccupancyGrid2D(40, 40, 0.05, -1.0, -1.0)
    for k in range(-12, 13):
        if gap and abs(k) <= 3:
            continue
        grid.set_occupied(0.5, k * 0.05)
    return grid


def plan(grid, start, goal, robot_radius=0.12, inflation=0.25):
    cost = grid.cost_map(robot_radius, inflation)
    return astar(cost, grid.width, grid.height,
                 grid.world_to_cell(*start), grid.world_to_cell(*goal)), cost


def test_octile():
    assert octile((0, 0), (3, 0)) == 3
    assert octile((0, 0), (2, 2)) == pytest.approx(2 * math.sqrt(2))


def test_straight_line_on_empty_grid():
    grid = OccupancyGrid2D(40, 40, 0.05, -1.0, -1.0)
    path, _ = plan(grid, (-0.5, 0.0), (0.5, 0.0))
    assert path[0] == grid.world_to_cell(-0.5, 0.0) and path[-1] == grid.world_to_cell(0.5, 0.0)
    assert len(path) == 21 and len({j for _, j in path}) == 1   # straight, one row


def test_goes_around_a_wall_with_clearance():
    grid = grid_with_wall()
    path, cost = plan(grid, (0.0, 0.0), (0.9, 0.0))
    assert path is not None
    for i, j in path:
        assert cost[grid.index(i, j)] < 100               # never within robot radius
    assert max(abs(grid.cell_to_world(i, j)[1]) for i, j in path) > 0.6  # went around


def test_uses_a_gap_wide_enough():
    grid = grid_with_wall(gap=True)   # 0.35 m gap > 2 * robot radius
    path, _ = plan(grid, (0.0, 0.0), (0.9, 0.0), robot_radius=0.1, inflation=0.1)
    assert max(abs(grid.cell_to_world(i, j)[1]) for i, j in path) < 0.2


def test_blocked_goal_and_unreachable():
    grid = grid_with_wall()
    assert plan(grid, (0.0, 0.0), (0.5, 0.0))[0] is None           # goal on the wall
    closed = OccupancyGrid2D(40, 40, 0.05, -1.0, -1.0)
    for k in range(40):
        closed.set_occupied(0.5, -1.0 + k * 0.05)                  # wall across the grid
    assert plan(closed, (0.0, 0.0), (0.9, 0.0))[0] is None


def test_escapes_when_starting_too_close():
    grid = grid_with_wall()
    path, cost = plan(grid, (0.42, 0.0), (0.0, 0.0))   # 8 cm from the wall: inside LETHAL
    assert path is not None
    assert cost[grid.index(*path[0])] >= 100 and cost[grid.index(*path[-1])] < 100
