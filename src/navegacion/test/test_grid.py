"""Occupancy grid: coordinates, log-odds sonar model, inflation, rolling and frontiers."""

import math

import numpy as np
import pytest

from navegacion.grid import LETHAL, OBSTACLE, UNKNOWN, CostField, OccupancyGrid2D

Y0 = 0.01  # beam just off a cell boundary, so a zero-width beam crosses one row of cells


def make_grid(**kwargs):
    return OccupancyGrid2D(40, 40, 0.05, -1.0, -1.0, **kwargs)  # 2 x 2 m centred on the origin


def cell(grid, x, y):
    return grid.world_to_cell(x, y)


def test_coordinates():
    grid = make_grid()
    assert grid.world_to_cell(0.0, 0.0) == (20, 20)
    assert grid.world_to_cell(-1.0, -1.0) == (0, 0)
    assert grid.world_to_cell(1.0, 0.0) is None              # outside
    assert grid.world_to_cell(math.nan, 0.0) is None
    assert grid.world_to_cell(math.inf, 0.0) is None
    assert grid.cell_to_world(20, 20) == pytest.approx((0.025, 0.025))
    assert grid.data.tolist() == [UNKNOWN] * 1600
    assert grid.contains(0.0, 0.0) and not grid.contains(0.95, 0.0, margin=0.1)


def test_invalid_parameters():
    with pytest.raises(ValueError):
        OccupancyGrid2D(0, 10, 0.05, 0, 0)
    with pytest.raises(ValueError):
        OccupancyGrid2D(10, 10, 0.05, 0, 0, occupied_threshold=40)


def test_echo_marks_obstacle_and_clears_the_beam():
    grid = make_grid()
    grid.update_range(0.0, Y0, 0.0, 0.5, half_angle=0.0, max_range=1.0)
    assert grid.is_occupied(*cell(grid, 0.5, Y0))
    assert grid.get(*cell(grid, 0.25, Y0)) < 50                # seen free
    assert grid.get(*cell(grid, 0.0, 0.5)) == UNKNOWN          # not seen
    assert grid.get(*cell(grid, 0.8, Y0)) == UNKNOWN           # behind the echo
    assert grid.changed


def test_no_echo_only_clears_up_to_max_range():
    grid = make_grid()
    grid.update_range(0.0, Y0, 0.0, math.inf, half_angle=0.0, max_range=0.5)
    assert grid.get(*cell(grid, 0.4, Y0)) < 50
    assert grid.get(*cell(grid, 0.7, Y0)) == UNKNOWN
    assert not grid.changed


def test_spurious_echo_is_cleared_by_later_readings():
    grid = make_grid()
    grid.update_range(0.0, Y0, 0.0, 0.5, 0.0, 1.0)            # false echo at 0.5 m
    for _ in range(3):
        grid.update_range(0.0, Y0, 0.0, 0.8, 0.0, 1.0)        # the beam now goes through it
    assert not grid.is_occupied(*cell(grid, 0.5, Y0))


def test_no_echo_does_not_erase_a_confirmed_obstacle():
    """An HC-SR04 gets no echo from inclined surfaces: that must not erase a wall."""
    grid = make_grid()
    for _ in range(10):
        grid.update_range(0.0, Y0, 0.0, 0.5, 0.13, 1.0)
    for _ in range(30):                                       # 1 s of silence at 30 Hz
        grid.update_range(0.0, Y0, 0.0, math.inf, 0.13, 1.0)
    assert grid.is_occupied(*cell(grid, 0.5, Y0))


def test_single_echo_marks_only_the_centre_of_the_arc():
    grid = make_grid()
    grid.update_range(0.0, Y0, 0.0, 0.9, half_angle=0.13, max_range=1.5)
    occupied_y = [grid.cell_to_world(i, j)[1] for j in range(40) for i in range(40)
                  if grid.is_occupied(i, j)]
    assert occupied_y
    width = max(occupied_y) - min(occupied_y) + 0.05
    assert width < 2 * 0.9 * math.tan(0.13)                   # narrower than the whole arc


def test_doorway_seen_free_is_not_closed_by_one_edge_echo():
    grid = make_grid()
    for _ in range(5):                                        # looking through the doorway
        grid.update_range(0.0, Y0, 0.0, math.inf, 0.0, 1.0)
        grid.update_range(0.0, Y0 + 0.05, 0.0, math.inf, 0.0, 1.0)
    grid.update_range(0.0, Y0, 0.0, 0.6, 0.13, 1.0)           # echo from the door frame
    assert not grid.is_occupied(*cell(grid, 0.6, Y0))


def test_obstacles_saturate_and_change_in_bounded_time():
    grid = make_grid(log_odds_max=3.5)
    for _ in range(100):
        grid.update_range(0.0, Y0, 0.0, 0.5, 0.0, 1.0)
    i, j = cell(grid, 0.5, Y0)
    assert grid.log_odds[j, i] == pytest.approx(3.5)
    n = 0
    while grid.is_occupied(i, j):                             # the obstacle moved away
        grid.update_range(0.0, Y0, 0.0, 0.9, 0.0, 1.0)
        n += 1
    assert n <= 10


def test_nan_and_negative_readings_are_ignored():
    grid = make_grid()
    grid.update_range(0.0, Y0, 0.0, math.nan, 0.13, 1.0)
    grid.update_range(0.0, Y0, 0.0, -1.0, 0.13, 1.0)
    grid.update_range(math.nan, Y0, 0.0, 0.5, 0.13, 1.0)
    assert not grid.known.any()


def test_reading_from_outside_the_grid():
    grid = make_grid()
    grid.update_range(-1.5, Y0, 0.0, 1.0, 0.13, 1.5)          # sensor outside, echo inside
    assert grid.is_occupied(*cell(grid, -0.5, Y0))
    grid.update_range(5.0, 5.0, 0.0, 1.0, 0.13, 1.5)          # entirely outside: nothing
    grid.update_range(0.0, 0.0, 0.0, 0.001, 0.13, 1.5)        # touching the sensor


def test_inflation():
    grid = make_grid()
    grid.set_occupied(0.0, 0.0)
    cost = grid.cost_map(robot_radius=0.12, inflation_radius=0.25)
    at = lambda x, y: cost[grid.index(*grid.world_to_cell(x, y))]  # noqa: E731
    assert at(0.0, 0.0) == OBSTACLE
    assert at(0.1, 0.0) == LETHAL                    # 2 cells: within the robot radius
    assert 0 < at(0.2, 0.0) < LETHAL                 # 4 cells: inflated, passable
    assert at(0.4, 0.0) == 0                         # beyond the inflation radius


def test_distance_field_and_cost_field():
    grid = make_grid()
    grid.set_occupied(0.0, 0.0)
    distance = grid.distance_field(0.3)
    field = CostField(grid, grid.cost_map(0.12, 0.25, distance), distance)
    assert field.distance_at(0.025, 0.025) == 0.0
    assert field.distance_at(0.175, 0.025) == pytest.approx(0.15)
    assert field.distance_at(0.9, 0.9) == math.inf
    assert field.distance_at(5.0, 5.0) == math.inf            # outside: unknown = free
    many = field.distance_at(np.array([0.025, 0.175]), np.array([0.025, 0.025]))
    assert many.tolist() == pytest.approx([0.0, 0.15])


def test_obstacle_distance_is_a_virtual_range():
    grid = make_grid()
    for _ in range(3):
        grid.update_range(0.0, Y0, 0.0, 0.5, 0.13, 1.0)
    assert grid.obstacle_distance(0.0, Y0, 0.0, 0.13, 1.0) == pytest.approx(0.5, abs=0.06)
    assert grid.obstacle_distance(0.0, Y0, math.pi, 0.13, 1.0) == math.inf


def test_extra_layer_replaced_on_each_update():
    grid = make_grid()
    grid.set_extra_obstacles([0.5, 0.51, -0.5], [0.0, 0.01, 0.0], min_points=2)
    assert grid.is_occupied(*cell(grid, 0.5, 0.0))
    assert not grid.is_occupied(*cell(grid, -0.5, 0.0))       # a single point: noise
    assert grid.changed
    grid.changed = False
    grid.set_extra_obstacles([], [])
    assert not grid.is_occupied(*cell(grid, 0.5, 0.0)) and grid.changed


def test_shift_keeps_the_world_positions():
    grid = make_grid()
    grid.set_occupied(0.3, 0.2)
    grid.shift(5, -3)
    assert grid.origin_x == pytest.approx(-0.75) and grid.origin_y == pytest.approx(-1.15)
    assert grid.is_occupied(*cell(grid, 0.3, 0.2))
    grid.shift(100, 0)                                        # all out: everything unknown
    assert not grid.known.any()


def test_forget_uncertain_keeps_confirmed_obstacles():
    grid = make_grid()
    grid.update_range(0.0, Y0, 0.0, 0.5, 0.0, 1.0)            # seen once
    grid.set_occupied(-0.5, Y0)                               # bump: certain
    grid.forget_uncertain(0.0, 0.0, 1.0)
    assert not grid.is_occupied(*cell(grid, 0.5, Y0))
    assert grid.is_occupied(*cell(grid, -0.5, Y0))


def test_frontiers():
    grid = make_grid()
    for _ in range(3):
        grid.update_range(0.0, Y0, 0.0, math.inf, 0.0, 0.5)
    mask = grid.frontier_mask()
    assert mask.any()
    assert not mask[cell(grid, 0.9, 0.9)[1], cell(grid, 0.9, 0.9)[0]]


def test_degenerate_inputs_do_not_raise():
    grid = make_grid()
    grid.update_range(0.0, 0.0, 0.0, math.inf, 0.13, math.inf)
    assert grid.obstacle_distance(0.0, 0.0, 0.0, 0.13, math.inf) == math.inf
    assert grid.obstacle_distance(math.nan, 0.0, 0.0, 0.13, 1.0) == math.inf
    grid.set_extra_obstacles([math.nan, math.inf, 1e300], [0.0, 0.0, 0.0])
    grid.forget_uncertain(math.nan, 0.0, 1.0)
    assert not grid.known.any() and not grid.extra.any()
