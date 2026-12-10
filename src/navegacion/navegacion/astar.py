"""A* path planning on an inflated cost map (no ROS dependencies, so it is unit-tested).

The grid is 8-connected: a step costs its length (1 or sqrt(2) cells) times
(1 + cost_weight * cell_cost / 100), so paths prefer cells far from obstacles. The heuristic
is the octile distance, the exact length on an empty 8-connected grid: it never overestimates,
so the path found is optimal for the given costs.

Rules:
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

from navegacion.grid import LETHAL, OBSTACLE

SQRT2 = math.sqrt(2.0)
NEIGHBOURS = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
              (1, 1, SQRT2), (1, -1, SQRT2), (-1, 1, SQRT2), (-1, -1, SQRT2)]
ESCAPE_PENALTY = 10.0  # cost multiplier for steps through LETHAL cells while escaping


def octile(a, b) -> float:
    """Shortest path length between two cells on an empty 8-connected grid."""
    dx, dy = abs(a[0] - b[0]), abs(a[1] - b[1])
    return max(dx, dy) + (SQRT2 - 1.0) * min(dx, dy)


def astar(cost, width: int, height: int, start, goal, cost_weight: float = 3.0):
    """Cheapest path from start to goal, as a list of (i, j) cells including both.

    cost: flat cost map (index = j * width + i), as made by OccupancyGrid2D.cost_map.
    Returns None if there is no path (goal blocked, out of the grid or unreachable).
    """
    def inside(c):
        return 0 <= c[0] < width and 0 <= c[1] < height

    def cell_cost(c):
        return cost[c[1] * width + c[0]]

    if not inside(start) or not inside(goal) or cell_cost(goal) >= LETHAL:
        return None
    if start == goal:
        return [start]

    g = {start: 0.0}
    parent = {start: None}
    open_heap = [(octile(start, goal), 0.0, start)]
    closed = set()
    while open_heap:
        _, g_current, current = heapq.heappop(open_heap)
        if current in closed:
            continue
        if current == goal:
            return _reconstruct(parent, goal)
        closed.add(current)
        current_lethal = cell_cost(current) >= LETHAL
        for di, dj, length in NEIGHBOURS:
            nxt = (current[0] + di, current[1] + dj)
            if not inside(nxt) or nxt in closed:
                continue
            c = cell_cost(nxt)
            if c >= OBSTACLE or (c >= LETHAL and not current_lethal):
                continue
            if di and dj and (cell_cost((current[0] + di, current[1])) >= OBSTACLE
                              or cell_cost((current[0], current[1] + dj)) >= OBSTACLE):
                continue  # no corner cutting
            step = length * (1.0 + cost_weight * min(c, LETHAL - 1) / 100.0)
            if c >= LETHAL:
                step *= ESCAPE_PENALTY
            g_next = g_current + step
            if g_next < g.get(nxt, math.inf):
                g[nxt] = g_next
                parent[nxt] = current
                heapq.heappush(open_heap, (g_next + octile(nxt, goal), g_next, nxt))
    return None


def _reconstruct(parent, goal):
    path = [goal]
    while parent[path[-1]] is not None:
        path.append(parent[path[-1]])
    path.reverse()
    return path
