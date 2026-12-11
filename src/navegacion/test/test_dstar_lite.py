"""D* Lite against A*: same optimal cost on random maps, also after incremental changes."""

import random

import pytest

from navegacion.astar import astar, path_cost
from navegacion.dstar_lite import DStarLite
from navegacion.grid import OccupancyGrid2D


def costs_match(cost, width, height, a, b):
    if a is None or b is None:
        return a is None and b is None
    return path_cost(cost, width, height, a) == path_cost(cost, width, height, b)


@pytest.mark.parametrize("move_start", [False, True])
def test_matches_astar_on_random_changing_maps(move_start):
    rng = random.Random(7)
    for _ in range(60):
        grid = OccupancyGrid2D(30, 30, 0.05, 0.0, 0.0)
        planner = DStarLite(30, 30)
        start, goal = (2, 2), (27, 27)
        for _ in range(6):
            for _ in range(rng.randint(0, 6)):
                grid.set_occupied(rng.uniform(0, 1.5), rng.uniform(0, 1.5))
            cost = grid.cost_map(0.12, 0.25)
            a = astar(cost, 30, 30, start, goal)
            b = planner.plan(cost, start, goal)
            assert costs_match(cost, 30, 30, a, b)
            if b is not None:
                assert b[0] == start and b[-1] == goal
                if move_start and len(b) > 3:
                    start = b[3]


def test_obstacles_can_also_disappear():
    grid = OccupancyGrid2D(30, 30, 0.05, 0.0, 0.0)
    for k in range(30):
        grid.set_occupied(0.75, k * 0.05)          # wall across the whole grid
    planner = DStarLite(30, 30)
    assert planner.plan(grid.cost_map(0.12, 0.25), (2, 15), (27, 15)) is None
    grid.log_odds[:, 15] = 0.0                     # the wall vanishes (false echoes)
    grid.known[:, 15] = False
    cost = grid.cost_map(0.12, 0.25)
    path = planner.plan(cost, (2, 15), (27, 15))
    assert costs_match(cost, 30, 30, path, astar(cost, 30, 30, (2, 15), (27, 15)))


def test_repair_is_cheaper_than_a_new_search():
    grid = OccupancyGrid2D(80, 80, 0.05, 0.0, 0.0)
    planner = DStarLite(80, 80)
    path = planner.plan(grid.cost_map(0.12, 0.25), (5, 40), (75, 40))
    first = planner.expansions
    grid.set_occupied(3.0, 3.0)                    # small change away from the path
    path = planner.plan(grid.cost_map(0.12, 0.25), path[3], (75, 40))
    assert planner.repaired and planner.expansions < first / 3


def test_degenerate_requests():
    grid = OccupancyGrid2D(10, 10, 0.05, 0.0, 0.0)
    cost = grid.cost_map(0.12, 0.25)
    planner = DStarLite(10, 10)
    assert planner.plan(cost, (1, 1), (1, 1)) == [(1, 1)]
    assert planner.plan(cost, (1, 1), (20, 1)) is None
    assert planner.plan(cost, None, (1, 1)) is None
    grid.set_occupied(0.4, 0.4)
    assert planner.plan(grid.cost_map(0.12, 0.25), (1, 1), (8, 8)) is None  # goal lethal
    with pytest.raises(ValueError):
        planner.plan([0] * 4, (1, 1), (2, 2))
