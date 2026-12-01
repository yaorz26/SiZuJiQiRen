"""Local tracking and per-peer optimization for two planar pose graphs."""

from dataclasses import dataclass

import numpy as np
from scipy.optimize import least_squares
from scipy.sparse import lil_matrix

from .mapping import Mapper
from .registration import features, local_match, thin
from .se2 import between, compose, inverse, transform, wrap


@dataclass(frozen=True)
class Edge:
    start: int
    stop: int
    measurement: np.ndarray
    sigma: tuple


def optimize(poses, edges, boundary, anchor, iterations):
    if len(poses) < 2:
        return poses.copy()
    start = np.array([edge.start for edge in edges], dtype=int)
    stop = np.array([edge.stop for edge in edges], dtype=int)
    measurements = np.array([edge.measurement for edge in edges])
    weights = 1 / np.array([edge.sigma for edge in edges])
    ids = np.array([item[0] for item in boundary], dtype=int)
    remote = np.array([item[1] for item in boundary]).reshape(-1, 3)
    cross = np.array([item[2] for item in boundary]).reshape(-1, 3)
    cross_weights = np.array([1 / .10, 1 / .10, 1 / .085])
    first = int(anchor)
    jacobian = lil_matrix((3 * (len(edges) + len(boundary)), 3 * (len(poses) - first)), dtype=int)
    for row, variables in enumerate(list(zip(start, stop)) + [(i,) for i in ids]):
        for index in variables:
            if index >= first:
                jacobian[3 * row:3 * row + 3, 3 * (index - first):3 * (index - first + 1)] = 1

    def residual(values):
        updated = np.vstack((poses[:first], values.reshape(-1, 3)))
        prediction = between(updated[start], updated[stop]) - measurements
        prediction[:, 2] = wrap(prediction[:, 2])
        external = between(updated[ids], remote) - cross
        external[:, 2] = wrap(external[:, 2])
        return np.r_[(prediction * weights).ravel(), (external * cross_weights).ravel()]

    fit = least_squares(residual, poses[first:].ravel(), jac_sparsity=jacobian.tocsr(),
                        max_nfev=iterations, loss='soft_l1', f_scale=2.0)
    result = np.vstack((poses[:first], fit.x.reshape(-1, 3)))
    result[:, 2] = wrap(result[:, 2])
    return result


class Peer:
    def __init__(self, number, angles, maximum, resolution):
        self.number = number
        self.angles = angles
        self.maximum = maximum
        self.points = []
        self.descriptors = []
        self.odometry = []
        self.tracking = []
        self.edges = []
        self.poses = None
        self.mapper = Mapper(angles, resolution)

    def ingest(self, observations):
        for observation in observations:
            points, descriptor = features(observation, self.angles, self.maximum)
            index = len(self.points)
            self.points.append(thin(points))
            self.descriptors.append(descriptor)
            if index == 0:
                self.odometry.append(np.zeros(3))
                self.tracking.append(np.zeros(3))
                self.mapper.update(observation, self.tracking[-1])
                continue
            delta = observation.increment
            self.odometry.append(compose(self.odometry[-1], delta))
            self.edges.append(Edge(index - 1, index, delta, (.17, .17, .16)))
            prior = self.tracking[-1]
            submap = thin(np.concatenate([transform(between(prior, self.tracking[j]), self.points[j])
                                           for j in range(max(0, index - 3), index)]))
            corrected = local_match(self.points[index], submap, delta)
            if corrected is not None:
                self.edges.append(Edge(index - 1, index, corrected, (.06, .06, .045)))
            self.tracking.append(compose(prior, corrected if corrected is not None else delta))
            self.mapper.update(observation, self.tracking[-1])

    def finish_local(self):
        self.poses = optimize(np.array(self.tracking), self.edges, [], anchor=True, iterations=45)
        return self.poses.copy()

    def summary(self):
        return np.array(self.descriptors), self.poses.copy()

    def keyframes(self, indexes):
        return {index: self.points[index].copy() for index in sorted(indexes)}

    def state_message(self, edges):
        return {index: self.poses[index].copy() for index in sorted({edge[self.number] for edge in edges})}

    def step(self, edges, previous_remote):
        boundary = [(edge[self.number], previous_remote[edge[1 - self.number]],
                     edge[2] if self.number == 0 else inverse(edge[2])) for edge in edges]
        previous = self.poses
        current = optimize(previous, self.edges, boundary, anchor=self.number == 0, iterations=12)
        previous_step = current - previous
        previous_step[:, 2] = wrap(previous_step[:, 2])
        self.poses = previous + .72 * previous_step
        self.poses[:, 2] = wrap(self.poses[:, 2])
