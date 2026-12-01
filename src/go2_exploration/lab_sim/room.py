"""Continuous room geometry and an imperfect planar lidar for the lab benchmark."""

from dataclasses import dataclass
from pathlib import Path

import numpy as np
from scipy import ndimage

from .model import Lab


ROOM_PROFILE = Path(__file__).with_name('room_profile.json')


@dataclass(frozen=True)
class Surface:
    name: str
    center: tuple
    size: tuple
    yaw: float = 0.
    reflectivity: float = .95

    def coordinates(self, xy):
        c, s = np.cos(self.yaw), np.sin(self.yaw)
        rotation = np.array([[c, -s], [s, c]])
        return (xy - self.center) @ rotation


class RoomLab(Lab):
    def __init__(self, protocol, scene, profile):
        super().__init__(protocol, scene)
        self.profile = profile
        self.surfaces = [Surface(row['name'], tuple(row['center_m']), tuple(row['size_m']),
                                 np.deg2rad(row.get('yaw_deg', 0.)), row.get('reflectivity', .95))
                         for row in profile['surfaces']]
        rng = np.random.default_rng(profile['layout_seed'])
        for x, y, size in self.cartons:
            center = (np.array([x, y]) + size / 2) * self.resolution
            center += rng.uniform(-profile['box_shift_m'], profile['box_shift_m'], 2)
            extent = self.resolution * size * rng.uniform(.92, 1.04, 2)
            yaw = np.deg2rad(rng.uniform(-profile['box_yaw_deg'], profile['box_yaw_deg']))
            self.surfaces.append(Surface('carton', tuple(center), tuple(extent), yaw, .83))
        floor = (self.cells_xy + .5) * self.resolution
        self.occupied.fill(False)
        self.safe.fill(True)
        for surface in self.surfaces:
            offset = np.abs(surface.coordinates(floor)) - np.array(surface.size) / 2
            self.occupied |= (offset <= 0.).all(axis=-1)
            self.safe &= np.linalg.norm(np.maximum(offset, 0.), axis=-1) >= protocol['robot_radius_m'] + .02
        x, y = self.starts[0]
        connected, _ = ndimage.label(~self.occupied)
        self.reachable = (connected == connected[y, x]) & ~self.occupied
        for x, y in self.starts:
            if not self.safe[y, x] or not self.reachable[y, x]:
                raise ValueError(f'Invalid start for furnished room: {(x, y)}')

    def moving_obstacles(self, seconds, peer_centers=()):
        objects = [Surface('robot', tuple(center), (.36, .36), reflectivity=.80) for center in peer_centers]
        cart = self.profile['cart']
        if cart['enter_s'] <= seconds < cart['leave_s']:
            fraction = (seconds - cart['enter_s']) / (cart['leave_s'] - cart['enter_s'])
            center = (1 - fraction) * np.array(cart['start_m']) + fraction * np.array(cart['end_m'])
            objects.append(Surface('moving_cart', tuple(center), tuple(cart['size_m']), reflectivity=.88))
        return objects


class RoomLidar:
    def __init__(self, lab, protocol, profile):
        self.lab = lab
        self.maximum = protocol['lidar_range_m']
        self.angles = np.linspace(-np.pi, np.pi, protocol['lidar_beams'], endpoint=False)
        self.profile = profile['sensor']
        self.distances = np.arange(0, self.maximum + lab.resolution / 6, lab.resolution / 3)
        self.static = self.pack(lab.surfaces)

    @staticmethod
    def pack(surfaces):
        center = np.array([s.center for s in surfaces])
        half = np.array([s.size for s in surfaces]) / 2
        yaw = np.array([s.yaw for s in surfaces])
        rotation = np.stack((np.cos(yaw), np.sin(yaw), -np.sin(yaw), np.cos(yaw)), axis=-1).reshape(-1, 2, 2)
        return center, half, rotation, np.array([s.reflectivity for s in surfaces])

    def raycast(self, poses, directions, dynamic):
        parameters = self.static
        if dynamic:
            parameters = tuple(np.concatenate((static, extra)) for static, extra in zip(parameters, self.pack(dynamic)))
        centers, half, rotations, reflectivity = parameters
        relative = np.einsum('nsi,sji->nsj', poses[:, None, :2] - centers, rotations)
        velocity = np.einsum('ni,sji->nsj', directions, rotations)
        parallel = np.abs(velocity) < 1e-10
        divide = np.where(parallel, 1., velocity)
        a = (-half - relative) / divide
        b = (half - relative) / divide
        near = np.where(parallel, -np.inf, np.minimum(a, b))
        far = np.where(parallel, np.inf, np.maximum(a, b))
        entry = near.max(axis=2)
        exit = far.min(axis=2)
        usable = (entry >= 0) & (entry <= exit) & ~np.any(parallel & (np.abs(relative) > half), axis=2)
        distance = np.where(usable, entry, np.inf)
        beam = np.arange(len(directions))
        which = distance.argmin(axis=1)
        normal = near[beam, which].argmax(axis=1)
        incidence = np.abs(velocity[beam, which, normal])
        return distance[beam, which], incidence, reflectivity[which]

    def scan_pose(self, pose, previous, seconds, rng, bias, dynamic=()):
        cfg = self.profile
        fraction = np.linspace(-cfg['sweep_fraction'], 0., len(self.angles))
        movement = pose - previous
        movement[2] = (movement[2] + np.pi) % (2 * np.pi) - np.pi
        poses = pose + fraction[:, None] * movement
        angle = self.angles + poses[:, 2] + rng.normal(0, cfg['bearing_sd_rad'], len(self.angles))
        direction = np.stack((np.cos(angle), np.sin(angle)), axis=1)
        distance, incidence, albedo = self.raycast(poses, direction, dynamic)
        hit = distance <= self.maximum
        clipped = np.minimum(distance, self.maximum)
        bias = cfg['bias_memory'] * bias + rng.normal(0, cfg['bias_step_m'])
        sd = cfg['range_floor_sd_m'] + cfg['range_sd_per_m'] * clipped
        noise = bias + rng.normal(0, sd)
        lost = hit & (rng.random(len(hit)) < (1 - albedo + cfg['grazing_loss'] * (1 - incidence) ** 2))
        occluded = abs((self.angles - cfg['shadow_center_rad'] + np.pi) % (2 * np.pi) - np.pi) <= cfg['shadow_half_angle_rad']
        lost |= occluded & (rng.random(len(hit)) < cfg['shadow_loss'])
        lost |= rng.random(len(hit)) < cfg['beam_loss']
        if any(start <= seconds < stop for start, stop in cfg['scan_gaps_s']):
            lost[:] = True
        close_returns = (~lost) & (rng.random(len(hit)) < cfg['short_echo_probability'])
        ranges = np.where(hit, np.clip(distance + noise, .06, self.maximum), self.maximum)
        ranges[close_returns] = np.minimum(ranges[close_returns], rng.uniform(.18, .70, close_returns.sum()))
        ranges[lost] = np.nan
        return ranges, (hit | close_returns) & ~lost, bias

    def observe_pose(self, mapping, pose, ranges, hits):
        alpha = self.angles + pose[2]
        directions = np.column_stack((np.cos(alpha), np.sin(alpha)))
        points = pose[:2] + directions[:, None] * self.distances[None, :, None]
        limit = ranges - np.where(hits, .075, 0.)
        free = points[self.distances[None, :] <= limit[:, None]]
        occupied = pose[:2] + directions[hits] * ranges[hits, None]
        mapping.integrate(np.floor(free / self.lab.resolution).astype(int),
                          np.floor(occupied / self.lab.resolution).astype(int))


def obstructed(obstacles, xy, radius):
    return any(np.linalg.norm(np.maximum(np.abs(surface.coordinates(xy)) - np.array(surface.size) / 2, 0.))
               < radius for surface in obstacles)
