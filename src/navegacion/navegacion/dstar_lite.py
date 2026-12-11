"""D* Lite: incremental replanning on a changing cost map (no ROS dependencies).

The robot discovers obstacles while it drives (one forward sensor), so the cost map keeps
changing a little and the path has to be re-planned from a start that moves. A* starts from
scratch every time; D* Lite (Koenig & Likhachev, 2002) searches backwards from the goal and,
when some cells change, repairs only the part of the search those changes affect.

Same graph as A* (navegacion.astar.Graph): 8-connected, integer costs from the inflated map,
escape from LETHAL cells allowed. The result is also optimal, so for the same cost map it costs
exactly what A* finds (the unit tests check it on random maps). Integer costs matter: with
floats, a rounding error in a key comparison can leave a vertex of the optimal path stale.

g(s)   = cost-to-goal found so far, rhs(s) = one-step lookahead min_{s'} c(s, s') + g(s').
A vertex is locally inconsistent when g != rhs; the priority queue holds those.
"""

import heapq

import numpy as np

from navegacion.astar import INF, Graph, as_list
from navegacion.grid import LETHAL


class DStarLite:
    def __init__(self, width: int, height: int, cost_weight: float = 3.0,
                 max_changed_fraction: float = 0.25):
        self.width, self.height = width, height
        self.graph = Graph(width, height, cost_weight)
        # beyond this fraction of changed cells a fresh search is cheaper than a repair
        self.max_changed_fraction = max_changed_fraction
        self.goal = None
        self.cost_array = None
        self.expansions = 0  # vertices expanded by the last plan() (for tests and logs)
        self.repaired = False  # the last plan() reused the previous search

    def reset(self):
        self.goal = None
        self.cost_array = None

    # --- internals ------------------------------------------------------------------------

    def _key(self, s):
        m = min(self.g[s], self.rhs[s])
        return (m + self.graph.heuristic(self.start, s) + self.km, m)

    def _push(self, s):
        key = self._key(s)
        self.open[s] = key
        heapq.heappush(self.heap, (key[0], key[1], s))

    def _top(self):
        """Smallest valid (key, s) of the queue, dropping stale heap entries."""
        heap, open_ = self.heap, self.open
        while heap:
            k1, k2, s = heap[0]
            if open_.get(s) == (k1, k2):
                return (k1, k2), s
            heapq.heappop(heap)
        return (INF, INF), None

    def _update_vertex(self, u):
        g, rhs = self.g, self.rhs
        if u != self.goal:
            best = INF
            edge = self.graph.edge
            for v, diagonal, side_a, side_b in self.graph.neighbours[u]:
                gv = g[v]
                if gv == INF:
                    continue
                c = edge(u, v, diagonal, side_a, side_b)
                if c != INF and c + gv < best:
                    best = c + gv
            rhs[u] = best
        if g[u] != rhs[u]:
            self._push(u)
        else:
            self.open.pop(u, None)

    def _compute(self, max_expansions):
        expansions = 0
        g, rhs = self.g, self.rhs
        neighbours = self.graph.neighbours
        while True:
            top_key, u = self._top()
            if u is None or (top_key >= self._key(self.start)
                             and rhs[self.start] == g[self.start]):
                break
            expansions += 1
            if expansions > max_expansions:
                break
            heapq.heappop(self.heap)
            del self.open[u]
            new_key = self._key(u)
            if top_key < new_key:
                self._push(u)
            elif g[u] > rhs[u]:
                g[u] = rhs[u]
                for p, _, _, _ in neighbours[u]:
                    self._update_vertex(p)
            else:
                g[u] = INF
                self._update_vertex(u)
                for p, _, _, _ in neighbours[u]:
                    self._update_vertex(p)
        self.expansions = expansions

    def _initialize(self, cost_list, cost_array, start, goal):
        n = self.width * self.height
        self.graph.cost = cost_list
        self.cost_array = cost_array
        self.goal = goal
        self.start = start
        self.last_start = start
        self.km = 0
        self.g = [INF] * n
        self.rhs = [INF] * n
        self.rhs[goal] = 0
        self.open = {}
        self.heap = []
        self._push(goal)

    def _apply_changes(self, cost_list, cost_array):
        changed = np.flatnonzero(self.cost_array != cost_array)
        if len(changed) > self.max_changed_fraction * self.width * self.height:
            return False
        self.graph.cost = cost_list
        self.cost_array = cost_array
        affected = set()
        neighbours = self.graph.neighbours
        for x in changed.tolist():
            # every edge whose cost depends on cell x starts at x or at one of its neighbours
            affected.add(x)
            for p, _, _, _ in neighbours[x]:
                affected.add(p)
        for u in affected:
            self._update_vertex(u)
        return True

    # --- interface ------------------------------------------------------------------------

    def plan(self, cost, start, goal, max_expansions=None):
        """Cheapest path start -> goal as a list of (i, j) cells (both included), or None.

        Successive calls with the same goal reuse the previous search: only the cost changes
        since the last call and the robot's motion are processed.
        """
        width, height = self.width, self.height
        self.repaired = False
        if start is None or goal is None:
            return None
        if not (0 <= start[0] < width and 0 <= start[1] < height
                and 0 <= goal[0] < width and 0 <= goal[1] < height):
            return None
        cost_array = np.asarray(cost).ravel()
        if cost_array.shape[0] != width * height:
            raise ValueError("cost map size does not match the planner's grid")
        s, t = start[1] * width + start[0], goal[1] * width + goal[0]
        if int(cost_array[t]) >= LETHAL:
            self.reset()
            return None
        if s == t:
            return [start]
        cost_list = as_list(cost_array)
        max_expansions = max_expansions or 4 * width * height
        if self.goal != t or self.cost_array is None:
            self._initialize(cost_list, cost_array.copy(), s, t)
        else:
            self.km += self.graph.heuristic(self.last_start, s)
            self.last_start = s
            self.start = s
            if self._apply_changes(cost_list, cost_array.copy()):
                self.repaired = True
            else:
                self._initialize(cost_list, cost_array.copy(), s, t)
        self._compute(max_expansions)
        path = self._extract()
        if path is None and self.expansions > max_expansions:
            self.reset()  # interrupted: do not reuse a half-done search
        return path

    def _extract(self):
        s = self.start
        if self.rhs[s] == INF:
            return None
        g, edge = self.g, self.graph.edge
        path = [s]
        for _ in range(self.width * self.height):
            if s == self.goal:
                return [self.graph.cell(u) for u in path]
            best, best_v = INF, None
            for v, diagonal, side_a, side_b in self.graph.neighbours[s]:
                if g[v] == INF:
                    continue
                c = edge(s, v, diagonal, side_a, side_b)
                if c != INF and c + g[v] < best:
                    best, best_v = c + g[v], v
            if best_v is None:
                return None
            s = best_v
            path.append(s)
        return None
