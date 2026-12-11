"""Occupancy grid built from a range sensor, and its inflated cost map (no ROS dependencies).

Cells are addressed as (i, j): i = column (x), j = row (y); the flat index is j * width + i,
the same row-major layout as nav_msgs/OccupancyGrid, whose origin is the corner of cell (0, 0).

Each cell holds the log-odds of being occupied (0 = 50 %, "no idea"). Every reading adds
evidence with an inverse sensor model of the ultrasonic cone:

  - cells the beam crosses before the echo: free evidence (log_odds_miss),
  - cells on the arc at the measured distance: occupied evidence (log_odds_hit),
  - both weighted by how close the cell is to the beam axis (the edges of the cone are less
    certain: a single echo from the side of a doorway only marks the centre of the arc),
  - no echo (+inf): only weak free evidence (log_odds_no_echo). An HC-SR04 also gets no echo
    from inclined or soft surfaces and from objects closer than its minimum range, so "no echo"
    must not erase an obstacle that was seen many times.

The log-odds are clamped to [log_odds_min, log_odds_max]: a cell seen many times can still
change, after a bounded number of contrary readings. A cell is occupied when its probability
is >= occupied_threshold %.

A second, separate layer holds obstacles from another sensor (e.g. the camera's triangulated
points): it is replaced as a whole on each update and merged when building the cost map.

The cost map is computed from the distance of each cell to the nearest obstacle (a distance
field limited to the inflation radius), which the path follower also uses for collision checks.
"""

import math

import numpy as np

UNKNOWN = -1

# Cost map values (the planners use them):
FREE_COST = 0
LETHAL = 100     # within robot_radius of an obstacle: the robot's centre cannot go there
OBSTACLE = 101   # the obstacle cell itself (never traversable); published as 100


def logit(p: float) -> float:
    return math.log(p / (1.0 - p))


class OccupancyGrid2D:
    """Fixed-size occupancy grid in a world frame (e.g. odom); it can be shifted (rolling)."""

    def __init__(self, width: int, height: int, resolution: float,
                 origin_x: float, origin_y: float,
                 log_odds_hit: float = 0.85, log_odds_miss: float = -0.4,
                 log_odds_no_echo: float = -0.05,
                 log_odds_min: float = -2.0, log_odds_max: float = 3.5,
                 occupied_threshold: int = 65):
        if width <= 0 or height <= 0 or resolution <= 0.0:
            raise ValueError("width, height and resolution must be > 0")
        if not 50 < occupied_threshold < 100:
            raise ValueError("occupied_threshold must be in (50, 100)")
        if log_odds_min >= 0.0 or log_odds_max <= 0.0:
            raise ValueError("log_odds_min must be < 0 < log_odds_max")
        self.width, self.height = int(width), int(height)
        self.resolution = float(resolution)
        self.origin_x, self.origin_y = float(origin_x), float(origin_y)
        self.log_odds_hit = log_odds_hit
        self.log_odds_miss = log_odds_miss
        self.log_odds_no_echo = log_odds_no_echo
        self.log_odds_min = log_odds_min
        self.log_odds_max = log_odds_max
        self.occupied_threshold = occupied_threshold
        self.occupied_log_odds = logit(occupied_threshold / 100.0)
        self.log_odds = np.zeros((self.height, self.width), np.float32)
        self.known = np.zeros((self.height, self.width), bool)
        self.extra = np.zeros((self.height, self.width), bool)  # other sensors' obstacles
        self.changed = False  # set when a cell becomes or stops being occupied

    # --- coordinates ----------------------------------------------------------------------

    def in_bounds(self, i: int, j: int) -> bool:
        return 0 <= i < self.width and 0 <= j < self.height

    def index(self, i: int, j: int) -> int:
        return j * self.width + i

    def world_to_cell(self, x: float, y: float):
        """World point -> (i, j), or None if it falls outside the grid (or is not finite)."""
        if not (math.isfinite(x) and math.isfinite(y)):
            return None
        i = math.floor((x - self.origin_x) / self.resolution)
        j = math.floor((y - self.origin_y) / self.resolution)
        return (i, j) if self.in_bounds(i, j) else None

    def cell_to_world(self, i: int, j: int):
        """Centre of cell (i, j) in the world frame."""
        return (self.origin_x + (i + 0.5) * self.resolution,
                self.origin_y + (j + 0.5) * self.resolution)

    def contains(self, x: float, y: float, margin: float = 0.0) -> bool:
        """True if (x, y) is inside the grid, at least `margin` m from its edges."""
        return (self.origin_x + margin <= x < self.origin_x + self.width * self.resolution - margin
                and self.origin_y + margin <= y
                < self.origin_y + self.height * self.resolution - margin)

    # --- values ---------------------------------------------------------------------------

    def occupied_mask(self) -> np.ndarray:
        """(height, width) bool: occupied by the range sensor or by the extra layer."""
        return (self.known & (self.log_odds >= self.occupied_log_odds)) | self.extra

    @property
    def data(self) -> np.ndarray:
        """Flat int8 array as nav_msgs/OccupancyGrid: -1 unknown, 0 free .. 100 occupied."""
        p = np.rint(100.0 / (1.0 + np.exp(-self.log_odds))).astype(np.int8)
        p = np.where(self.known, p, np.int8(UNKNOWN))
        p[self.extra] = 100
        return p.ravel()

    def get(self, i: int, j: int) -> int:
        if self.extra[j, i]:
            return 100
        if not self.known[j, i]:
            return UNKNOWN
        return int(round(100.0 / (1.0 + math.exp(-float(self.log_odds[j, i])))))

    def is_occupied(self, i: int, j: int) -> bool:
        return bool(self.extra[j, i]
                    or (self.known[j, i] and self.log_odds[j, i] >= self.occupied_log_odds))

    def set_occupied(self, x: float, y: float):
        """Mark the cell under a world point as surely occupied (e.g. a bump)."""
        cell = self.world_to_cell(x, y)
        if cell is not None:
            i, j = cell
            was = self.is_occupied(i, j)
            self.log_odds[j, i] = self.log_odds_max
            self.known[j, i] = True
            self.changed |= not was

    def set_extra_obstacles(self, xs, ys, min_points: int = 1):
        """Replace the extra obstacle layer with the cells holding >= min_points points."""
        xs, ys = np.asarray(xs, float).ravel(), np.asarray(ys, float).ravel()
        mask = np.zeros_like(self.extra)
        limit = 1e6   # beyond any grid; also avoids integer overflow in the cast below
        ok = np.isfinite(xs) & np.isfinite(ys) & (np.abs(xs) < limit) & (np.abs(ys) < limit)
        i = np.floor((xs[ok] - self.origin_x) / self.resolution).astype(np.int64)
        j = np.floor((ys[ok] - self.origin_y) / self.resolution).astype(np.int64)
        inside = (i >= 0) & (i < self.width) & (j >= 0) & (j < self.height)
        if inside.any():
            counts = np.bincount(j[inside] * self.width + i[inside],
                                 minlength=self.width * self.height)
            mask = (counts >= max(1, min_points)).reshape(self.height, self.width)
        if not np.array_equal(mask, self.extra):
            self.changed = True
        self.extra = mask

    def forget_uncertain(self, x: float, y: float, radius: float, keep_above: float = None):
        """Reset to unknown the weakly occupied cells within radius of (x, y).

        Cells whose log-odds are below keep_above (default: half of log_odds_max) are forgotten:
        obstacles seen only a few times (likely false echoes) disappear, obstacles confirmed
        many times stay. Used by the recovery behaviours.
        """
        keep_above = self.log_odds_max / 2.0 if keep_above is None else keep_above
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(radius)):
            return
        window = self._window(x, y, radius)
        if window is None:
            return
        sl, dist = window
        weak = (dist <= radius) & self.known[sl] & (self.log_odds[sl] < keep_above) \
            & (self.log_odds[sl] >= self.occupied_log_odds)
        if weak.any():
            self.log_odds[sl][weak] = 0.0
            self.known[sl][weak] = False
            self.changed = True

    def _window(self, x, y, radius):
        """(slice, distance of each cell centre to (x, y)) of the cells within the box."""
        i0 = max(0, math.floor((x - radius - self.origin_x) / self.resolution))
        i1 = min(self.width - 1, math.floor((x + radius - self.origin_x) / self.resolution))
        j0 = max(0, math.floor((y - radius - self.origin_y) / self.resolution))
        j1 = min(self.height - 1, math.floor((y + radius - self.origin_y) / self.resolution))
        if i0 > i1 or j0 > j1:
            return None
        cx = self.origin_x + (np.arange(i0, i1 + 1) + 0.5) * self.resolution
        cy = self.origin_y + (np.arange(j0, j1 + 1) + 0.5) * self.resolution
        dist = np.hypot(cx[None, :] - x, cy[:, None] - y)
        return (slice(j0, j1 + 1), slice(i0, i1 + 1)), dist

    # --- sensor update --------------------------------------------------------------------

    def _cone(self, x0, y0, heading, half_angle, reach):
        """Cells of the cone: (slice, range, angular weight, in-cone mask) or None."""
        window = self._window(x0, y0, reach)
        if window is None:
            return None
        sl, r = window
        j0, i0 = sl[0].start, sl[1].start
        cx = self.origin_x + (np.arange(i0, sl[1].stop) + 0.5) * self.resolution
        cy = self.origin_y + (np.arange(j0, sl[0].stop) + 0.5) * self.resolution
        bearing = np.arctan2(cy[:, None] - y0, cx[None, :] - x0) - heading
        bearing = np.abs((bearing + np.pi) % (2.0 * np.pi) - np.pi)
        # a cell is in the cone if any part of it is: allow its half size seen from the sensor
        slack = np.arctan2(0.5 * self.resolution, np.maximum(r, 0.5 * self.resolution))
        in_cone = bearing <= half_angle + slack
        if half_angle > 0.0:
            weight = 1.0 - 0.5 * np.clip(bearing / half_angle, 0.0, 1.0) ** 2
        else:
            weight = np.ones_like(r)
        return sl, r, weight, in_cone

    def update_range(self, x0: float, y0: float, heading: float, distance: float,
                     half_angle: float, max_range: float):
        """Integrate one range reading taken at (x0, y0) looking along `heading`.

        distance: measured range in m (math.inf = no echo).
        half_angle: half of the beam width.
        max_range: readings beyond it are not trusted: the beam only clears (weakly) up to
                   max_range and no obstacle is marked.
        """
        if not (math.isfinite(x0) and math.isfinite(y0) and math.isfinite(heading)):
            return
        if math.isnan(distance) or distance < 0.0 or not 0.0 < max_range < 1e3:
            return
        hit = math.isfinite(distance) and distance <= max_range
        band = 0.75 * self.resolution  # half thickness of the arc where the echo came from
        reach = distance + band if hit else max_range
        cone = self._cone(x0, y0, heading, max(0.0, half_angle), reach)
        if cone is None:
            return
        sl, r, weight, in_cone = cone
        delta = np.zeros_like(r)
        if hit:
            arc = in_cone & (np.abs(r - distance) <= band)
            free = in_cone & (r < distance - band)
            delta[free] = self.log_odds_miss * weight[free]
            delta[arc] = self.log_odds_hit * weight[arc]
            seen = arc | free
        else:
            seen = in_cone & (r <= max_range)
            delta[seen] = self.log_odds_no_echo * weight[seen]
        if not seen.any():
            return
        before = self.known[sl] & (self.log_odds[sl] >= self.occupied_log_odds)
        values = np.clip(self.log_odds[sl] + delta, self.log_odds_min, self.log_odds_max)
        self.log_odds[sl] = np.where(seen, values, self.log_odds[sl])
        self.known[sl] |= seen
        after = self.known[sl] & (self.log_odds[sl] >= self.occupied_log_odds)
        if not np.array_equal(before, after):
            self.changed = True

    def obstacle_distance(self, x0: float, y0: float, heading: float, half_angle: float,
                          max_range: float) -> float:
        """Distance from (x0, y0) to the nearest occupied cell in the cone (math.inf if none).

        A "virtual range": what the sensor should see according to the map, used when the
        real sensor gets no echo.
        """
        if not (math.isfinite(x0) and math.isfinite(y0) and math.isfinite(heading)
                and 0.0 < max_range < 1e3):
            return math.inf
        cone = self._cone(x0, y0, heading, max(0.0, half_angle), max_range)
        if cone is None:
            return math.inf
        sl, r, _, in_cone = cone
        mask = in_cone & self.occupied_mask()[sl] & (r <= max_range)
        if not mask.any():
            return math.inf
        # distance to the cell's near edge, not its centre
        return max(0.0, float(r[mask].min()) - 0.5 * self.resolution)

    # --- rolling --------------------------------------------------------------------------

    def shift(self, di: int, dj: int):
        """Move the grid by (di, dj) cells: the origin moves by (di, dj) * resolution, the
        cells that stay inside keep their values and the new ones are unknown."""
        if di == 0 and dj == 0:
            return
        for name, fill in (("log_odds", 0.0), ("known", False), ("extra", False)):
            old = getattr(self, name)
            new = np.full_like(old, fill)
            src_i, dst_i = _overlap(di, self.width)
            src_j, dst_j = _overlap(dj, self.height)
            if src_i is not None and src_j is not None:
                new[dst_j, dst_i] = old[src_j, src_i]
            setattr(self, name, new)
        self.origin_x += di * self.resolution
        self.origin_y += dj * self.resolution
        self.changed = True

    # --- frontiers ------------------------------------------------------------------------

    def frontier_mask(self) -> np.ndarray:
        """(height, width) bool: known free cells next (4-connected) to an unknown cell.

        Free = seen more often empty than occupied (log-odds < 0): with no echo the evidence
        is weak, but an empty room never gives an echo."""
        free = self.known & (self.log_odds < 0.0) & ~self.extra
        unknown = ~self.known & ~self.extra
        near_unknown = np.zeros_like(unknown)
        near_unknown[1:, :] |= unknown[:-1, :]
        near_unknown[:-1, :] |= unknown[1:, :]
        near_unknown[:, 1:] |= unknown[:, :-1]
        near_unknown[:, :-1] |= unknown[:, 1:]
        return free & near_unknown

    # --- cost map -------------------------------------------------------------------------

    def distance_field(self, max_distance: float) -> np.ndarray:
        """(height, width) distance (m) from each cell centre to the nearest occupied cell
        centre, up to max_distance (cells farther away hold math.inf)."""
        occupied = self.occupied_mask()
        dist = np.full((self.height, self.width), np.inf)
        if not occupied.any():
            return dist
        reach = math.ceil(max_distance / self.resolution)
        h, w = self.height, self.width
        for dj in range(-reach, reach + 1):
            for di in range(-reach, reach + 1):
                d = math.hypot(di, dj) * self.resolution
                if d > max_distance + 1e-9:
                    continue
                src_i, dst_i = _overlap(di, w)
                src_j, dst_j = _overlap(dj, h)
                if src_i is None or src_j is None:
                    continue
                view = dist[dst_j, dst_i]
                np.minimum(view, np.where(occupied[src_j, src_i], d, np.inf), out=view)
        return dist

    def cost_map(self, robot_radius: float, inflation_radius: float, distance=None):
        """Inflated cost map (flat int16 array like `data`) for planning with the robot as a point.

        OBSTACLE on occupied cells, LETHAL up to robot_radius from them (the robot's body would
        touch the obstacle), then a cost decreasing linearly to 0 at inflation_radius, so paths
        keep some clearance when there is room. Unknown cells are free (optimistic: with one
        forward-looking sensor most of the map is unknown).
        """
        inflation_radius = max(inflation_radius, robot_radius)
        if distance is None:
            distance = self.distance_field(inflation_radius)
        cost = np.zeros(distance.shape, np.int16)
        span = inflation_radius - robot_radius
        near = distance <= inflation_radius + 1e-9
        if span > 0.0:
            c = np.floor(99.0 * (1.0 - (distance - robot_radius) / span))
            cost[near] = np.clip(c[near], 1, 99)
        else:
            cost[near] = 1
        cost[distance <= robot_radius + 1e-9] = LETHAL
        cost[distance == 0.0] = OBSTACLE
        return cost.ravel()


def _overlap(shift: int, size: int):
    """(source slice, destination slice) so that destination[k] = source[k + shift]."""
    if abs(shift) >= size:
        return None, None
    if shift >= 0:
        return slice(shift, size), slice(0, size - shift)
    return slice(0, size + shift), slice(-shift, size)


class CostField:
    """Read-only view of a cost map and its distance field, for collision checks."""

    def __init__(self, grid: OccupancyGrid2D, cost, distance):
        self.width, self.height = grid.width, grid.height
        self.resolution = grid.resolution
        self.origin_x, self.origin_y = grid.origin_x, grid.origin_y
        self.cost = np.asarray(cost).reshape(grid.height, grid.width)
        self.distance = distance

    def _cells(self, xs, ys):
        i = np.floor((np.asarray(xs, float) - self.origin_x) / self.resolution)
        j = np.floor((np.asarray(ys, float) - self.origin_y) / self.resolution)
        with np.errstate(invalid="ignore"):
            inside = (i >= 0) & (i < self.width) & (j >= 0) & (j < self.height)
        return (np.where(inside, i, 0).astype(np.int64),
                np.where(inside, j, 0).astype(np.int64), inside)

    def distance_at(self, xs, ys):
        """Distance to the nearest obstacle (inf if far or outside the grid), vectorised."""
        i, j, inside = self._cells(xs, ys)
        return np.where(inside, self.distance[j, i], np.inf)

    def cost_at(self, xs, ys):
        """Cost (0 outside the grid), vectorised."""
        i, j, inside = self._cells(xs, ys)
        return np.where(inside, self.cost[j, i], 0)
