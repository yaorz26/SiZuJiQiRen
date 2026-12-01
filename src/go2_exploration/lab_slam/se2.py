"""Planar rigid transforms represented as (x, y, yaw) in metres and radians."""

import numpy as np


def wrap(angle):
    return (angle + np.pi) % (2 * np.pi) - np.pi


def rotate(xy, yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    x, y = np.moveaxis(xy, -1, 0)
    return np.stack((c * x - s * y, s * x + c * y), axis=-1)


def transform(pose, points):
    return rotate(points, pose[..., 2]) + pose[..., :2]


def compose(left, right):
    return np.concatenate((transform(left, right[..., :2]), wrap(left[..., 2] + right[..., 2])[..., None]), axis=-1)


def inverse(pose):
    yaw = -pose[..., 2]
    return np.concatenate((rotate(-pose[..., :2], yaw), wrap(yaw)[..., None]), axis=-1)


def between(left, right):
    return compose(inverse(left), right)
