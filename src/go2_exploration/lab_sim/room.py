"""Continuous room geometry and an imperfect planar lidar for the lab benchmark."""

from dataclasses import dataclass
import json
from pathlib import Path

import numpy as np
from scipy import ndimage

from .model import Lab
from .sparse_scan import collect_packet, Packet


ROOM_PROFILE = Path(__file__).with_name('room_profile.json')


def read_room_profile(path):
    profile = json.loads(path.read_text(encoding='utf-8'))
    base_name = profile.pop('base_profile', None)
    if base_name is None:
        return profile
    base = read_room_profile(path.with_name(base_name))
    for key, value in profile.items():
        base[key] = {**base[key], **value} if isinstance(base.get(key), dict) and isinstance(value, dict) else value
    return base


@dataclass
class LidarLink:
    """A robot-local sensor stream with bounded drift and burst dropouts."""

    cfg: dict
    rng: np.random.Generator
    range_bias: float = 0.
    bearing_bias: float = 0.
    until_s: float | None = None
    scan_phase: float = 0.
    last_packet: Packet | None = None

    def advance(self, seconds):
        self.range_bias = self.drift(self.range_bias, 'range_step_m', 'range_limit_m')
        self.bearing_bias = self.drift(self.bearing_bias, 'bearing_step_rad', 'bearing_limit_rad')
        if self.until_s is not None:
            if seconds < self.until_s:
                return False
            self.until_s = None
            return True
        if seconds >= self.cfg['earliest_s'] and self.rng.random() < self.cfg['burst_probability_per_scan']:
            self.until_s = seconds + self.rng.uniform(*self.cfg['duration_s'])
            return False
        return True

    def drift(self, current, step_key, limit_key):
        limit = self.cfg[limit_key]
        return float(np.clip(self.cfg['memory'] * current + self.rng.normal(0., self.cfg[step_key]), -limit, limit))


def gait_offset(heading, steps, phase, cfg):
    """Small fore-aft and lateral body oscillation relative to discrete waypoints."""
    angle = heading * np.pi / 2
    forward = np.array([np.cos(angle), np.sin(angle)])
    lateral = np.array([-forward[1], forward[0]])
    cycle = phase + steps * cfg['phase_step_rad']
    offset = (cfg['lateral_m'] * np.sin(cycle) * lateral
              + cfg['forward_m'] * np.sin(cycle + np.pi / 4) * forward)
    return offset, cfg['yaw_rad'] * np.sin(cycle - np.pi / 6)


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
        self.collision_surfaces = RoomLidar.pack(self.surfaces)[:3] if 'gait' in profile else None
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

    def clear_step(self, start, stop, radius, seconds):
        center, half, rotations = self.collision_surfaces
        moving = self.moving_obstacles(seconds)
        if moving:
            center, half, rotations = [np.concatenate((static, dynamic)) for static, dynamic in
                                       zip((center, half, rotations), RoomLidar.pack(moving)[:3], strict=True)]
        segments = max(1, int(np.ceil(np.linalg.norm(stop - start) / .035)))
        samples = np.linspace(start, stop, segments + 1)
        offset = np.einsum('nsi,sji->nsj', samples[:, None] - center, rotations)
        distance = np.linalg.norm(np.maximum(np.abs(offset) - half, 0.), axis=-1)
        return bool(np.all(distance >= radius + .0175))


class RoomLidar:
    def __init__(self, lab, protocol, profile):
        self.lab = lab
        self.maximum = protocol['lidar_range_m']
        self.angles = np.linspace(-np.pi, np.pi, protocol['lidar_beams'], endpoint=False)
        self.profile = profile['sensor']
        self.cluster = self.profile.get('clustered_returns')
        self.distances = np.arange(0, self.maximum + lab.resolution / 6, lab.resolution / 3)
        self.static = self.pack(lab.surfaces)

    @staticmethod
    def pack(surfaces):
        center = np.array([s.center for s in surfaces])
        half = np.array([s.size for s in surfaces]) / 2
        yaw = np.array([s.yaw for s in surfaces])
        rotation = np.stack((np.cos(yaw), np.sin(yaw), -np.sin(yaw), np.cos(yaw)), axis=-1).reshape(-1, 2, 2)
        return center, half, rotation, np.array([s.reflectivity for s in surfaces])

    def raycast(self, poses, directions, dynamic, with_surface=False):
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
        result = distance[beam, which], incidence, reflectivity[which]
        return (*result, which) if with_surface else result

    def scan_pose(self, pose, previous, seconds, rng, bias, dynamic=(), link=None, interval=.6, attitude=(0., 0.)):
        cfg = self.profile
        if link is not None:
            online = link.advance(seconds)
            if self.cluster:
                points, link.last_packet = collect_packet(self, pose, previous, rng, dynamic, link,
                                                          interval, attitude, online)
                return (*points, link.range_bias)
            if not online:
                return np.full(len(self.angles), np.nan), np.zeros(len(self.angles), dtype=bool), link.range_bias
            bias = link.range_bias
        fraction = np.linspace(-cfg['sweep_fraction'], 0., len(self.angles))
        movement = pose - previous
        movement[2] = (movement[2] + np.pi) % (2 * np.pi) - np.pi
        poses = pose + fraction[:, None] * movement
        angle = self.angles + poses[:, 2] + rng.normal(0, cfg['bearing_sd_rad'], len(self.angles))
        if link is not None:
            angle += link.bearing_bias
        direction = np.stack((np.cos(angle), np.sin(angle)), axis=1)
        distance, incidence, albedo = self.raycast(poses, direction, dynamic)
        hit = distance <= self.maximum
        clipped = np.minimum(distance, self.maximum)
        if link is None:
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
