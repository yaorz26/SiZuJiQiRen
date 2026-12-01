"""Scan descriptors and robust 2D point registration."""

from dataclasses import dataclass

import numpy as np
from scipy.spatial import cKDTree

from .se2 import compose, transform, wrap


@dataclass(frozen=True)
class Match:
    pose: np.ndarray
    overlap: float
    rmse: float

    @property
    def score(self):
        return self.overlap - 1.5 * self.rmse


def features(observation, angles, maximum):
    ranges = observation.ranges
    valid = np.isfinite(ranges)
    hits = observation.returns & valid
    measured = ranges[hits]
    theta = angles[hits]
    points = measured[:, None] * np.stack((np.cos(theta), np.sin(theta)), axis=-1)
    filled = ranges if valid.all() else np.where(valid, ranges, np.median(ranges[valid]) if valid.any() else maximum)
    bearing_signature = np.abs(np.fft.rfft(filled / maximum))[1:15] / len(ranges)
    histogram, _ = np.histogram(np.clip(ranges[valid] / maximum, 0, 1), bins=12, range=(0, 1))
    descriptor = np.r_[2.5 * bearing_signature, histogram / len(ranges)]
    return points, descriptor


def thin(points, cell=.07):
    if not len(points):
        return points
    _, indices = np.unique(np.floor(points / cell).astype(int), axis=0, return_index=True)
    return points[np.sort(indices)]


def refine(source, target, seed, tree, radius=.38, iterations=14):
    pose = np.array(seed)
    for _ in range(iterations):
        moved = transform(pose, source)
        distances, indices = tree.query(moved)
        eligible = distances < radius
        if eligible.sum() < 10:
            break
        trim = max(.065, np.quantile(distances[eligible], .86))
        keep = eligible & (distances <= trim)
        if keep.sum() < 8:
            break
        a, b = moved[keep], target[indices[keep]]
        a_center, b_center = a.mean(axis=0), b.mean(axis=0)
        u, _, vt = np.linalg.svd((a - a_center).T @ (b - b_center))
        rotation = vt.T @ u.T
        if np.linalg.det(rotation) < 0:
            vt[-1] *= -1
            rotation = vt.T @ u.T
        yaw = np.arctan2(rotation[1, 0], rotation[0, 0])
        delta = np.r_[b_center - rotation @ a_center, yaw]
        pose = compose(delta, pose)
        if np.linalg.norm(delta) < 1e-4:
            break
    return pose


def evaluate(source, target, pose, tree, close):
    moved = transform(pose, source)
    forward = tree.query(moved)[0]
    reverse = cKDTree(moved).query(target)[0]
    use_forward = forward < close
    use_reverse = reverse < close
    overlap = min(float(use_forward.mean()), float(use_reverse.mean()))
    distances = np.r_[forward[use_forward], reverse[use_reverse]]
    rmse = float(np.sqrt(np.mean(distances ** 2))) if len(distances) else close
    return Match(pose, overlap, rmse)


def local_match(source, target, prediction):
    if min(len(source), len(target)) < 12:
        return None
    tree = cKDTree(target)
    pose = refine(source, target, prediction, tree, iterations=10)
    if (np.linalg.norm(pose[:2] - prediction[:2]) > .28
            or abs(wrap(pose[2] - prediction[2])) > .16):
        return None
    moved = transform(pose, source)
    nearby = tree.query(moved)[0]
    if np.mean(nearby < .16) < .55:
        return None
    return pose


def cross_match(source, target):
    if min(len(source), len(target)) < 12:
        return Match(np.zeros(3), 0., .18)
    tree = cKDTree(target)
    trials = []
    for k in range(4):
        guess = np.array([0., 0., wrap(k * np.pi / 2)])
        pose = refine(source, target, guess, tree, radius=.52, iterations=15)
        if np.linalg.norm(pose[:2]) <= 1.25:
            trials.append(evaluate(source, target, pose, tree, .18))
    return max(trials, key=lambda trial: trial.score, default=Match(np.zeros(3), 0., .18))
