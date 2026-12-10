"""Occupancy grid: coordinates, range sensor updates and inflation."""

import math

import pytest

from navegacion.grid import LETHAL, OBSTACLE, UNKNOWN, OccupancyGrid2D


def make_grid():
    return OccupancyGrid2D(40, 40, 0.05, -1.0, -1.0)  # 2 x 2 m centred on the origin


def test_coordinates():
    grid = make_grid()
    assert grid.world_to_cell(0.0, 0.0) == (20, 20)
    assert grid.world_to_cell(-1.0, -1.0) == (0, 0)
    assert grid.world_to_cell(1.0, 0.0) is None              # outside
    assert grid.cell_to_world(20, 20) == pytest.approx((0.025, 0.025))
    assert grid.data == [UNKNOWN] * 1600


def test_echo_marks_obstacle_and_clears_the_beam():
    grid = make_grid()
    grid.update_range(0.0, 0.0, 0.0, 0.5, half_angle=0.0, max_range=1.0)
    assert grid.is_occupied(*grid.world_to_cell(0.5, 0.0))
    assert grid.get(*grid.world_to_cell(0.25, 0.0)) == 40    # 50 - miss
    assert grid.get(*grid.world_to_cell(0.0, 0.5)) == UNKNOWN  # not seen
    assert grid.changed


def test_no_echo_only_clears_up_to_max_range():
    grid = make_grid()
    grid.update_range(0.0, 0.0, 0.0, math.inf, half_angle=0.0, max_range=0.5)
    assert grid.get(*grid.world_to_cell(0.4, 0.0)) == 40
    assert grid.get(*grid.world_to_cell(0.7, 0.0)) == UNKNOWN
    assert not grid.changed


def test_spurious_echo_is_cleared_by_later_readings():
    grid = make_grid()
    grid.update_range(0.0, 0.0, 0.0, 0.5, 0.0, 1.0)          # false echo at 0.5 m
    for _ in range(3):
        grid.update_range(0.0, 0.0, 0.0, 0.8, 0.0, 1.0)      # the beam now goes through it
    assert not grid.is_occupied(*grid.world_to_cell(0.5, 0.0))


def test_beam_width_marks_an_arc():
    grid = make_grid()
    grid.update_range(0.0, 0.0, 0.0, 0.6, half_angle=0.13, max_range=1.0)
    # at 0.6 m the beam is ~0.16 m wide: an arc of cells across several rows (y) is marked
    rows = {j for j in range(40) for i in range(40) if grid.is_occupied(i, j)}
    assert len(rows) >= 3


def test_inflation():
    grid = make_grid()
    grid.set_occupied(0.0, 0.0)
    cost = grid.cost_map(robot_radius=0.12, inflation_radius=0.25)
    at = lambda x, y: cost[grid.index(*grid.world_to_cell(x, y))]  # noqa: E731
    assert at(0.0, 0.0) == OBSTACLE
    assert at(0.1, 0.0) == LETHAL                    # 2 cells: within the robot radius
    assert 0 < at(0.2, 0.0) < LETHAL                 # 4 cells: inflated, passable
    assert at(0.4, 0.0) == 0                         # beyond the inflation radius
