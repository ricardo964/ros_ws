"""Occupancy grid built from a range sensor, and its inflated cost map (no ROS dependencies).

Cells are addressed as (i, j): i = column (x), j = row (y); the flat index is j * width + i,
the same row-major layout as nav_msgs/OccupancyGrid, whose origin is the corner of cell (0, 0).

Cell values follow nav_msgs/OccupancyGrid: -1 = unknown, 0 = free ... 100 = occupied. Each
sensor reading moves the cells it sees: the cells the beam crosses lose `miss_decrement`, the
cells where it hit gain `hit_increment`. A cell is occupied when its value >= occupied_threshold,
so a single spurious echo can be cleared by later readings that see through it.
"""

import math

UNKNOWN = -1

# Cost map values (A* uses them):
FREE_COST = 0
LETHAL = 100     # within robot_radius of an obstacle: the robot's centre cannot go there
OBSTACLE = 101   # the obstacle cell itself (never traversable); published as 100


class OccupancyGrid2D:
    """Fixed-size occupancy grid in a world frame (e.g. odom)."""

    def __init__(self, width: int, height: int, resolution: float,
                 origin_x: float, origin_y: float,
                 hit_increment: int = 30, miss_decrement: int = 10,
                 occupied_threshold: int = 65):
        if width <= 0 or height <= 0 or resolution <= 0.0:
            raise ValueError("width, height and resolution must be > 0")
        self.width, self.height = width, height
        self.resolution = resolution
        self.origin_x, self.origin_y = origin_x, origin_y
        self.hit_increment = hit_increment
        self.miss_decrement = miss_decrement
        self.occupied_threshold = occupied_threshold
        self.data = [UNKNOWN] * (width * height)
        self.changed = False  # set when a cell becomes or stops being occupied

    # --- coordinates ----------------------------------------------------------------------

    def in_bounds(self, i: int, j: int) -> bool:
        return 0 <= i < self.width and 0 <= j < self.height

    def index(self, i: int, j: int) -> int:
        return j * self.width + i

    def world_to_cell(self, x: float, y: float):
        """World point -> (i, j), or None if it falls outside the grid."""
        i = math.floor((x - self.origin_x) / self.resolution)
        j = math.floor((y - self.origin_y) / self.resolution)
        return (i, j) if self.in_bounds(i, j) else None

    def cell_to_world(self, i: int, j: int):
        """Centre of cell (i, j) in the world frame."""
        return (self.origin_x + (i + 0.5) * self.resolution,
                self.origin_y + (j + 0.5) * self.resolution)

    # --- values ---------------------------------------------------------------------------

    def get(self, i: int, j: int) -> int:
        return self.data[self.index(i, j)]

    def is_occupied(self, i: int, j: int) -> bool:
        return self.get(i, j) >= self.occupied_threshold

    def _add(self, cell, delta: int):
        """Move a cell's value by delta (an unknown cell starts at 50, i.e. "no idea")."""
        index = self.index(*cell)
        old = self.data[index]
        new = max(0, min(100, (50 if old == UNKNOWN else old) + delta))
        self.data[index] = new
        was_occupied = old >= self.occupied_threshold
        if was_occupied != (new >= self.occupied_threshold):
            self.changed = True

    def set_occupied(self, x: float, y: float):
        """Mark the cell under a world point as occupied (e.g. a known obstacle)."""
        cell = self.world_to_cell(x, y)
        if cell is not None:
            self._add(cell, 100)

    # --- sensor update --------------------------------------------------------------------

    def _ray_cells(self, x0: float, y0: float, angle: float, length: float):
        """Cells crossed by a ray, in order, without repetitions (sampled every resolution/2)."""
        cells = []
        step = self.resolution / 2.0
        cos_a, sin_a = math.cos(angle), math.sin(angle)
        for k in range(int(length / step) + 1):
            d = min(k * step, length)
            cell = self.world_to_cell(x0 + d * cos_a, y0 + d * sin_a)
            if cell is None:
                break
            if not cells or cells[-1] != cell:
                cells.append(cell)
        return cells

    def update_range(self, x0: float, y0: float, heading: float, distance: float,
                     half_angle: float, max_range: float):
        """Integrate one range reading taken at (x0, y0) looking along `heading`.

        distance: measured range in m (math.inf = no echo).
        half_angle: half of the beam width; the beam is traced as a fan of rays, spaced so
                    consecutive rays are at most one cell apart at the hit distance.
        max_range: readings beyond it are not trusted: the beam only clears up to max_range
                   and no obstacle is marked.
        """
        hit = math.isfinite(distance) and distance <= max_range
        reach = distance if hit else max_range
        rays = max(1, math.ceil(2.0 * half_angle * reach / self.resolution) + 1)
        free, occupied = set(), set()
        for r in range(rays):
            angle = heading if rays == 1 else heading - half_angle + 2.0 * half_angle * r / (rays - 1)
            cells = self._ray_cells(x0, y0, angle, reach)
            if not cells:
                continue
            if hit:
                end = self.world_to_cell(x0 + reach * math.cos(angle), y0 + reach * math.sin(angle))
                if end is not None:
                    occupied.add(end)
                free.update(c for c in cells if c != end)
            else:
                free.update(cells)
        for cell in free - occupied:
            self._add(cell, -self.miss_decrement)
        for cell in occupied:
            self._add(cell, self.hit_increment)

    # --- cost map -------------------------------------------------------------------------

    def cost_map(self, robot_radius: float, inflation_radius: float):
        """Inflated cost map (flat list like `data`) for planning with the robot as a point.

        OBSTACLE on occupied cells, LETHAL up to robot_radius from them (the robot's body would
        touch the obstacle), then a cost decreasing linearly to 0 at inflation_radius, so paths
        keep some clearance when there is room. Unknown cells are free (optimistic: with one
        forward-looking sensor most of the map is unknown).
        """
        cost = [FREE_COST] * len(self.data)
        kernel = _inflation_kernel(robot_radius, max(inflation_radius, robot_radius),
                                   self.resolution)
        for index, value in enumerate(self.data):
            if value < self.occupied_threshold:
                continue
            i, j = index % self.width, index // self.width
            for di, dj, c in kernel:
                ni, nj = i + di, j + dj
                if self.in_bounds(ni, nj):
                    n = nj * self.width + ni
                    if c > cost[n]:
                        cost[n] = c
            cost[index] = OBSTACLE
        return cost


def _inflation_kernel(robot_radius: float, inflation_radius: float, resolution: float):
    """[(di, dj, cost)] for the cells around an obstacle cell, up to inflation_radius."""
    kernel = []
    reach = math.ceil(inflation_radius / resolution)
    for dj in range(-reach, reach + 1):
        for di in range(-reach, reach + 1):
            d = math.hypot(di, dj) * resolution
            if d > inflation_radius:
                continue
            if d <= robot_radius:
                c = LETHAL
            else:
                span = inflation_radius - robot_radius
                c = max(1, int(99 * (1.0 - (d - robot_radius) / span))) if span > 0 else 1
            kernel.append((di, dj, c))
    return kernel
