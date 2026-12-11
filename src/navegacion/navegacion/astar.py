"""A* path planning on an inflated cost map (no ROS dependencies, so it is unit-tested).

The grid is 8-connected: a step costs its length (1 or sqrt(2) cells) times
(1 + cost_weight * cell_cost / 100), so paths prefer cells far from obstacles. The heuristic
is the octile distance, the exact length on an empty 8-connected grid: it never overestimates,
so the path found is optimal for the given costs.

Costs are integers (SCALE units per cell, rounded up; the heuristic rounded down), so the
arithmetic is exact: A* and D* Lite find paths of exactly the same cost, and no rounding error
can break a tie the wrong way. Cells are flat indices (j * width + i) internally.

Rules (shared with D* Lite through `Graph`):
  - OBSTACLE cells are never entered; a diagonal step cannot cut the corner between two of
    them (the robot would scrape them).
  - LETHAL cells (too close to an obstacle for the robot's body) are not entered either...
  - ...unless the robot already starts inside one (e.g. after stopping close to an obstacle
    the sensor just detected): then it may move through LETHAL cells, at a high cost, until it
    leaves them. Since LETHAL cells can only be entered from LETHAL cells, this only allows
    escaping, never going back in.
"""

import heapq
import math
from functools import lru_cache

from navegacion.grid import LETHAL, OBSTACLE

SQRT2 = math.sqrt(2.0)
NEIGHBOURS = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
              (1, 1, SQRT2), (1, -1, SQRT2), (-1, 1, SQRT2), (-1, -1, SQRT2)]
ESCAPE_PENALTY = 10.0  # cost multiplier for steps through LETHAL cells while escaping
SCALE = 1000           # cost units per cell length
DIAGONAL_H = math.floor((SQRT2 - 1.0) * SCALE)
INF = math.inf


def octile(a, b) -> float:
    """Shortest path length between two cells on an empty 8-connected grid."""
    dx, dy = abs(a[0] - b[0]), abs(a[1] - b[1])
    return max(dx, dy) + (SQRT2 - 1.0) * min(dx, dy)


def as_list(cost):
    """Plain list of ints (element access on a list is much faster than on numpy)."""
    return cost.tolist() if hasattr(cost, "tolist") else list(cost)


@lru_cache(maxsize=4)
def neighbour_table(width: int, height: int):
    """For every cell index u: [(v, diagonal, side_a, side_b)] of its neighbours inside the
    grid (side_a/side_b: the two cells a diagonal step passes between, else -1)."""
    table = []
    for u in range(width * height):
        i, j = u % width, u // width
        row = []
        for di, dj, _ in NEIGHBOURS:
            a, b = i + di, j + dj
            if 0 <= a < width and 0 <= b < height:
                if di and dj:
                    row.append((b * width + a, True, j * width + a, b * width + i))
                else:
                    row.append((b * width + a, False, -1, -1))
        table.append(tuple(row))
    return tuple(table)


@lru_cache(maxsize=8)
def step_table(cost_weight: float):
    """(straight, diagonal): integer step cost into a cell, indexed by the cell's cost 0..100."""
    tables = []
    for length in (1.0, SQRT2):
        row = []
        for c in range(LETHAL + 1):
            step = length * SCALE * (1.0 + cost_weight * min(c, LETHAL - 1) / 100.0)
            if c >= LETHAL:
                step *= ESCAPE_PENALTY
            row.append(math.ceil(step - 1e-9))
        tables.append(tuple(row))
    return tuple(tables)


class Graph:
    """The 8-connected grid graph of a cost map (flat list), with integer edge costs."""

    def __init__(self, width: int, height: int, cost_weight: float):
        self.width, self.height = width, height
        self.neighbours = neighbour_table(width, height)
        self.straight, self.diagonal = step_table(float(cost_weight))
        self.cost = None

    def edge(self, u, v, diagonal, side_a, side_b):
        """Cost of the step u -> v (neighbours), or INF if not allowed."""
        cost = self.cost
        c = cost[v]
        if c >= OBSTACLE:
            return INF
        if c >= LETHAL and cost[u] < LETHAL:
            return INF
        if diagonal:
            if cost[side_a] >= OBSTACLE or cost[side_b] >= OBSTACLE:
                return INF
            return self.diagonal[c]
        return self.straight[c]

    def heuristic(self, u, v):
        w = self.width
        dx, dy = abs(u % w - v % w), abs(u // w - v // w)
        return SCALE * max(dx, dy) + DIAGONAL_H * min(dx, dy)

    def cell(self, u):
        return (u % self.width, u // self.width)


def astar(cost, width: int, height: int, start, goal, cost_weight: float = 3.0):
    """Cheapest path from start to goal, as a list of (i, j) cells including both.

    cost: flat cost map (index = j * width + i), as made by OccupancyGrid2D.cost_map.
    Returns None if there is no path (goal blocked, out of the grid or unreachable).
    """
    def inside(c):
        return c is not None and 0 <= c[0] < width and 0 <= c[1] < height

    if not inside(start) or not inside(goal):
        return None
    graph = Graph(width, height, cost_weight)
    graph.cost = cost = as_list(cost)
    s, t = start[1] * width + start[0], goal[1] * width + goal[0]
    if cost[t] >= LETHAL:
        return None
    if s == t:
        return [start]

    g = {s: 0}
    parent = {s: -1}
    # ties on f are broken towards the larger g (deeper nodes): fewer expansions
    open_heap = [(graph.heuristic(s, t), 0, s)]
    closed = set()
    neighbours, edge, heuristic = graph.neighbours, graph.edge, graph.heuristic
    while open_heap:
        _, neg_g, u = heapq.heappop(open_heap)
        if u in closed:
            continue
        if u == t:
            path = [t]
            while parent[path[-1]] != -1:
                path.append(parent[path[-1]])
            return [graph.cell(v) for v in reversed(path)]
        closed.add(u)
        g_u = -neg_g
        for v, diagonal, side_a, side_b in neighbours[u]:
            if v in closed:
                continue
            step = edge(u, v, diagonal, side_a, side_b)
            if step == INF:
                continue
            g_v = g_u + step
            if g_v < g.get(v, INF):
                g[v] = g_v
                parent[v] = u
                heapq.heappush(open_heap, (g_v + heuristic(v, t), -g_v, v))
    return None


def path_cost(cost, width, height, path, cost_weight: float = 3.0) -> float:
    """Total cost of a cell path in cell lengths (math.inf if a step is not allowed)."""
    graph = Graph(width, height, cost_weight)
    graph.cost = as_list(cost)
    total = 0
    for a, b in zip(path, path[1:]):
        u, v = a[1] * width + a[0], b[1] * width + b[0]
        for n, diagonal, side_a, side_b in graph.neighbours[u]:
            if n == v:
                total += graph.edge(u, v, diagonal, side_a, side_b)
                break
        else:
            return INF
    return total / SCALE
