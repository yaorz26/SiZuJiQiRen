"""Frontier bidding and four-connected grid navigation."""

from collections import deque
from dataclasses import dataclass
import math

import numpy as np
from scipy import ndimage

from ..scripts.frontiers import frontier_mask


@dataclass
class Bid:
    score: float
    goal: tuple
    path: deque


def neighbors(cell):
    x, y = cell
    return ((x - 1, y), (x + 1, y), (x, y - 1), (x, y + 1))


def shortest_tree(allowed, start):
    hops = np.full(allowed.shape, -1, dtype=np.int16)
    width = allowed.shape[1]
    height = allowed.shape[0]
    sx, sy = start
    hops[sy, sx] = 0
    todo = deque([start])
    parents = {}
    while todo:
        x, y = todo.popleft()
        distance = int(hops[y, x]) + 1
        for nx, ny in neighbors((x, y)):
            if 0 <= nx < width and 0 <= ny < height and allowed[ny, nx] and hops[ny, nx] < 0:
                hops[ny, nx] = distance
                parents[nx, ny] = (x, y)
                todo.append((nx, ny))
    return hops, parents


def eligible_bids(grid, resolution, position, radius, blocked_goals, peer=None, partition=None):
    frontier = frontier_mask(grid, resolution, border_value=0)
    if not frontier.any():
        return []
    obstacle_clearance = ndimage.distance_transform_edt(np.pad(grid != 100, 1))[1:-1, 1:-1]
    free = grid == 0
    allowed = free & (obstacle_clearance * resolution >= radius + resolution / np.sqrt(2))
    yy, xx = np.indices(grid.shape)
    if peer is not None:
        allowed &= np.hypot(xx - peer[0], yy - peer[1]) * resolution >= 2 * radius + .06
    hops, parents = shortest_tree(allowed, position)
    offset, nearest = ndimage.distance_transform_edt(~frontier, return_indices=True)
    candidates = (hops >= 2) & (offset * resolution <= .75)
    if partition is not None:
        left = xx < grid.shape[1] // 2
        candidates &= left if partition == 0 else ~left
    for x, y in blocked_goals:
        candidates &= np.hypot(xx - x, yy - y) * resolution >= .60

    ys, xs = np.nonzero(candidates)
    nearest_y, nearest_x = nearest[:, ys, xs]
    sample_radius = max(2, round(.95 / resolution))
    dy, dx = np.ogrid[-sample_radius:sample_radius + 1, -sample_radius:sample_radius + 1]
    disk = dx ** 2 + dy ** 2 <= sample_radius ** 2
    unknown = ndimage.convolve((grid == -1).astype(float), disk / disk.sum(), mode='constant')
    scores = (4.0 * unknown[nearest_y, nearest_x] - .30 * hops[ys, xs] * resolution
              - .55 * offset[ys, xs] * resolution
              + .20 * np.minimum(obstacle_clearance[ys, xs] * resolution, 1.0))
    bids = []
    for i in np.argsort(-scores, kind='stable'):
        x, y = int(xs[i]), int(ys[i])
        fx, fy = nearest_x[i], nearest_y[i]
        sample_count = 2 * max(abs(fy - y), abs(fx - x)) + 1
        line_y = np.rint(np.linspace(y, fy, sample_count)).astype(int)
        line_x = np.rint(np.linspace(x, fx, sample_count)).astype(int)
        if not free[line_y, line_x].all():
            continue
        goal = (x, y)
        if any(math.dist(goal, bid.goal) * resolution < .45 for bid in bids):
            continue
        path = deque()
        current = goal
        while current != position:
            path.appendleft(current)
            current = parents[current]
        bids.append(Bid(float(scores[i]), goal, path))
        if len(bids) == 12:
            break
    return bids
