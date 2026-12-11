"""Frontier-based exploration (Yamauchi, 1997), no ROS dependencies.

A frontier is a known free cell next to an unknown one: driving there reveals new space. The
frontier cells are grouped into 8-connected clusters; clusters smaller than min_size cells are
ignored (noise of the narrow sonar beam). The next goal is the reachable cell (cost < LETHAL)
of a cluster closest to the robot, excluding the cells near goals that already failed.
"""

import math
from collections import deque

import numpy as np

from navegacion.grid import LETHAL


def frontier_clusters(mask: np.ndarray, min_size: int = 5):
    """8-connected clusters of True cells of a (height, width) mask, as lists of (i, j)."""
    height, width = mask.shape
    seen = np.zeros_like(mask)
    clusters = []
    for j, i in zip(*np.nonzero(mask)):
        if seen[j, i]:
            continue
        seen[j, i] = True
        cluster, queue = [], deque([(int(i), int(j))])
        while queue:
            ci, cj = queue.popleft()
            cluster.append((ci, cj))
            for dj in (-1, 0, 1):
                for di in (-1, 0, 1):
                    ni, nj = ci + di, cj + dj
                    if 0 <= ni < width and 0 <= nj < height and mask[nj, ni] and not seen[nj, ni]:
                        seen[nj, ni] = True
                        queue.append((ni, nj))
        if len(cluster) >= min_size:
            clusters.append(cluster)
    return clusters


def choose_frontier(clusters, cost, width, robot_cell, blacklist=(), blacklist_cells=4,
                    min_distance_cells=4):
    """Cell to explore next: the closest admissible frontier cell, or None."""
    best, best_d = None, math.inf
    for cluster in clusters:
        for i, j in cluster:
            if cost[j * width + i] >= LETHAL:
                continue
            if any(abs(i - bi) <= blacklist_cells and abs(j - bj) <= blacklist_cells
                   for bi, bj in blacklist):
                continue
            d = math.hypot(i - robot_cell[0], j - robot_cell[1])
            if min_distance_cells <= d < best_d:
                best, best_d = (i, j), d
    return best
