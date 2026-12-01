"""Render occupancy evidence from ranges and estimated poses in a fixed canvas."""

import numpy as np


class Mapper:
    def __init__(self, angles, cell):
        self.angles = angles
        self.cell = cell
        radius = round(15. / cell)
        self.origin = np.full(2, -radius * cell)
        self.grid = np.zeros((2 * radius, 2 * radius), dtype=np.int16)

    def ids(self, points):
        x, y = np.floor((points - self.origin) / self.cell).astype(int).T
        height, width = self.grid.shape
        keep = (x >= 0) & (x < width) & (y >= 0) & (y < height)
        return np.unique(y[keep] * width + x[keep])

    def update(self, obs, pose):
        valid = np.isfinite(obs.ranges)
        if not valid.any():
            return
        ranges, returns = obs.ranges[valid], obs.returns[valid]
        alpha = self.angles[valid] + pose[2]
        directions = np.column_stack((np.cos(alpha), np.sin(alpha)))
        step = self.cell / 3
        distance = np.arange(0, ranges.max() + step, step)
        cloud = pose[:2] + directions[:, None] * distance[None, :, None]
        free_mask = distance[None, :] <= ranges[:, None] - np.where(returns, .075, 0)[:, None]
        hit = pose[:2] + directions[returns] * ranges[returns, None]
        hit_ids = self.ids(hit)
        free_ids = np.setdiff1d(self.ids(cloud[free_mask]), hit_ids, assume_unique=True)
        values = self.grid.ravel()
        values[free_ids] = np.maximum(-12, values[free_ids] - 1)
        values[hit_ids] = np.minimum(12, values[hit_ids] + 3)


def render(observations, poses, angles, cell):
    mapper = Mapper(angles, cell)
    for observation, pose in zip(observations, poses, strict=True):
        mapper.update(observation, pose)
    return mapper
