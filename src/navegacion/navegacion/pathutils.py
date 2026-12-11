"""Path helpers (no ROS dependencies): goal snapping, any-angle smoothing and densifying.

Smoothing: grid paths are 8-connected, so a diagonal line becomes a zig-zag of 45° steps.
Like Theta*, the smoothed path keeps a waypoint only where the straight line to the next one is
blocked. A shortcut is only taken if no cell under it is more expensive than the most expensive
cell of the grid path it replaces: smoothing never trades clearance for length.
"""

import math
from collections import deque

from navegacion.astar import as_list
from navegacion.grid import LETHAL, OBSTACLE


def nearest_free(cost, width, height, cell, max_cells: int):
    """Closest cell (BFS, 8-connected) to `cell` whose cost is < LETHAL, within max_cells
    steps, or None. A goal on or right next to an obstacle is moved here."""
    cost = as_list(cost)
    if cell is None or not (0 <= cell[0] < width and 0 <= cell[1] < height):
        return None
    if cost[cell[1] * width + cell[0]] < LETHAL:
        return cell
    seen = {cell}
    queue = deque([(cell, 0)])
    best, best_d = None, math.inf
    while queue:
        (i, j), steps = queue.popleft()
        if steps > max_cells:
            break
        if cost[j * width + i] < LETHAL:
            d = math.hypot(i - cell[0], j - cell[1])
            if d < best_d:
                best, best_d = (i, j), d
            continue
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                n = (i + di, j + dj)
                if n not in seen and 0 <= n[0] < width and 0 <= n[1] < height:
                    seen.add(n)
                    queue.append((n, steps + 1))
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
