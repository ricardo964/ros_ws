"""Path helpers (no ROS dependencies): goal snapping, any-angle smoothing and densifying.

Smoothing: grid paths are 8-connected, so a diagonal line becomes a zig-zag of 45° steps.
Like Theta*, the smoothed path keeps a waypoint only where the straight line to the next one is
blocked. A shortcut is only taken if no cell under it is more expensive than the most expensive
cell of the grid path it replaces: smoothing never trades clearance for length.
"""

import math

from navegacion.astar import as_list
from navegacion.grid import LETHAL, OBSTACLE


def reachable_cells(cost, width, height, start):
    """Cells reachable from start (8-connected, cost < LETHAL; a LETHAL start may leave)."""
    seen = {start}
    stack = [start]
    while stack:
        i, j = stack.pop()
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                n = (i + di, j + dj)
                if (n not in seen and 0 <= n[0] < width and 0 <= n[1] < height
                        and cost[n[1] * width + n[0]] < LETHAL):
                    seen.add(n)
                    stack.append(n)
    return seen


def nearest_free(cost, width, height, cell, max_cells: int, reachable_from=None):
    """Closest cell to `cell` whose cost is < LETHAL, within max_cells steps, or None.

    A goal on or right next to an obstacle is moved here. With reachable_from (the robot's
    cell), only cells the robot can reach count: a goal on a wall moves to the robot's side
    of it, not behind it.
    """
    cost = as_list(cost)
    if cell is None or not (0 <= cell[0] < width and 0 <= cell[1] < height):
        return None
    if cost[cell[1] * width + cell[0]] < LETHAL:
        return cell
    reachable = None
    if reachable_from is not None and 0 <= reachable_from[0] < width \
            and 0 <= reachable_from[1] < height:
        reachable = reachable_cells(cost, width, height, reachable_from)
    best, best_d = None, math.inf
    for dj in range(-max_cells, max_cells + 1):
        for di in range(-max_cells, max_cells + 1):
            i, j = cell[0] + di, cell[1] + dj
            if not (0 <= i < width and 0 <= j < height) or cost[j * width + i] >= LETHAL:
                continue
            if reachable is not None and (i, j) not in reachable:
                continue
            d = math.hypot(di, dj)
            if d <= max_cells and d < best_d:
                best, best_d = (i, j), d
    return best


def line_cells(a, b):
    """Every cell the segment between the centres of cells a and b touches (supercover)."""
    (x0, y0), (x1, y1) = a, b
    dx, dy = x1 - x0, y1 - y0
    nx, ny = abs(dx), abs(dy)
    sx, sy = (1 if dx > 0 else -1), (1 if dy > 0 else -1)
    cells = [(x0, y0)]
    ix = iy = 0
    x, y = x0, y0
    while ix < nx or iy < ny:
        # compare (0.5 + ix) / nx with (0.5 + iy) / ny without dividing
        decision = (1 + 2 * ix) * ny - (1 + 2 * iy) * nx
        if decision == 0:   # exactly through a corner: touch both side cells
            cells.append((x + sx, y))
            cells.append((x, y + sy))
            x += sx
            y += sy
            ix += 1
            iy += 1
        elif decision < 0:
            x += sx
            ix += 1
        else:
            y += sy
            iy += 1
        cells.append((x, y))
    return cells


def smooth(cost, width, height, path):
    """Any-angle version of a cell path: fewer waypoints, same or better clearance."""
    if path is None or len(path) <= 2:
        return path
    cost = as_list(cost)

    def c(cell):
        return cost[cell[1] * width + cell[0]]

    result = [path[0]]
    anchor = 0
    while anchor < len(path) - 1:
        # while escaping a LETHAL area follow the grid path exactly
        if c(path[anchor]) >= LETHAL:
            anchor += 1
            result.append(path[anchor])
            continue
        best = anchor + 1
        worst = max(c(path[anchor]), c(path[anchor + 1]))
        for k in range(anchor + 2, len(path)):
            worst = max(worst, c(path[k]))
            if worst >= LETHAL:
                break
            if all(c(cell) <= worst and c(cell) < OBSTACLE
                   for cell in line_cells(path[anchor], path[k])):
                best = k
            else:
                break
        anchor = best
        result.append(path[anchor])
    return result


def densify(points, spacing: float):
    """World polyline -> points every `spacing` m (keeps the first and last points)."""
    if len(points) < 2:
        return list(points)
    out = [points[0]]
    for (x0, y0), (x1, y1) in zip(points, points[1:]):
        length = math.hypot(x1 - x0, y1 - y0)
        n = max(1, math.ceil(length / spacing))
        for k in range(1, n + 1):
            out.append((x0 + (x1 - x0) * k / n, y0 + (y1 - y0) * k / n))
    return out
