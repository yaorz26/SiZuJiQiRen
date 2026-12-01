"""Collect synthetic scans and odometry without exposing reference poses to SLAM."""

from dataclasses import dataclass
import json
from pathlib import Path

import numpy as np

from ..lab_sim.model import Lab, Lidar, read_protocol
from ..lab_sim.room import LidarLink, RoomLab, RoomLidar, gait_offset
from ..lab_sim.sparse_scan import Packet, attitude_at_step
from .se2 import between, wrap


PROTOCOL = Path(__file__).with_name('protocol.json')


@dataclass(frozen=True)
class Observation:
    increment: np.ndarray
    ranges: np.ndarray
    returns: np.ndarray
    sensor_online: bool = True
    range_bias_m: float = 0.
    bearing_bias_rad: float = 0.
    packet: Packet | None = None


def sample_route(waypoints, stride, lab):
    poses = []
    for start, end in zip(waypoints, waypoints[1:]):
        start, end = np.array(start), np.array(end)
        offset = end - start
        length = int(np.abs(offset).sum())
        if np.count_nonzero(offset) != 1:
            raise ValueError('Each waypoint segment must follow one axis')
        move = np.sign(offset)
        heading = round(np.arctan2(move[1], move[0]) * 2 / np.pi) % 4
        distances = range(0, length + 1, stride)
        for step in range(length + 1):
            x, y = start + step * move
            if not lab.safe[y, x]:
                raise ValueError(f'The acquisition route intersects the footprint margin at {(x, y)}')
        for step in sorted(set(distances) | {length}):
            x, y = start + step * move
            poses.append((int(x), int(y), heading))
    return poses


def capture(protocol, scene, seed):
    base = read_protocol()
    base['lidar_range_m'] = protocol['lidar_range_m']
    room = protocol.get('room')
    gait = room.get('gait') if room else None
    continuity = room['sensor'].get('continuity') if room else None
    lab = RoomLab(base, 'branches', room) if room else Lab(base, 'branches')
    lidar = RoomLidar(lab, base, room) if room else Lidar(lab, base)
    all_records, all_truth = [], []
    routes = [sample_route(route, protocol['stride_cells'], lab) for route in protocol['routes'][scene]]
    for robot, route in enumerate(routes):
        range_rng = np.random.default_rng([seed, robot + 1, 1])
        odometry_rng = np.random.default_rng([seed, robot + 1, 2])
        movement_rng = np.random.default_rng([seed, robot + 1, 3])
        link = LidarLink(continuity, np.random.default_rng([seed, robot + 1, 40])) if continuity else None
        records, truth = [], []
        lidar_bias = 0.
        odom_bias = 0.
        gait_phase = movement_rng.uniform(-np.pi, np.pi)
        if room and lidar.cluster:
            link.scan_phase = gait_phase
        lattice_steps = 0
        for index, (x, y, heading) in enumerate(route):
            pose = np.array([(x + .5) * lab.resolution, (y + .5) * lab.resolution, wrap(heading * np.pi / 2)])
            if gait and index:
                px, py, _ = route[index - 1]
                moved = abs(x - px) + abs(y - py)
                lattice_steps += moved
                offset, yaw = gait_offset(heading, lattice_steps, gait_phase, gait)
                if not moved:
                    pose[:2] = truth[-1][:2]
                elif lab.clear_step(truth[-1][:2], pose[:2] + offset, base['robot_radius_m'], -1.):
                    pose[:2] += offset
                pose[2] = wrap(pose[2] + yaw)
            elif room and not gait:
                pose[:2] += .026 * np.sin(gait_phase + index * np.array([.93, 1.37]))
                pose[2] = wrap(pose[2] + .028 * np.sin(gait_phase + index * .64))
            step = np.zeros(3)
            if truth:
                step = between(truth[-1], pose)
                step[:2] *= protocol['translation_scale'][robot]
                step[:2] += odometry_rng.normal(0, protocol['translation_noise_m'], 2)
                step[2] = wrap(step[2] + protocol['yaw_bias_rad_per_frame'][robot]
                               + odometry_rng.normal(0, protocol['yaw_noise_rad']))
                if room:
                    noise = room['slam_odometry']
                    odom_bias = noise['bias_memory'] * odom_bias + odometry_rng.normal(0., noise['yaw_bias_step_rad'])
                    step[2] = wrap(step[2] + odom_bias)
                    if np.linalg.norm(step[:2]) > .1 and odometry_rng.random() < noise['slip_probability']:
                        step[0] *= 1. + noise['slip_fraction']
            if room:
                seconds = index * protocol['scan_period_s']
                previous = truth[-1] if truth else pose
                attitude = attitude_at_step(gait_phase, lattice_steps, gait) if lidar.cluster else (0., 0.)
                ranges, returns, lidar_bias = lidar.scan_pose(pose, previous, seconds, range_rng, lidar_bias,
                                                              lab.moving_obstacles(seconds), link,
                                                              interval=protocol['scan_period_s'], attitude=attitude)
            else:
                ranges, returns = lidar.scan((x, y), heading, range_rng)
            records.append(Observation(step, ranges, returns,
                                       link.until_s is None if link else True,
                                       link.range_bias if link else 0., link.bearing_bias if link else 0.,
                                       link.last_packet if link else None))
            truth.append(pose)
        all_records.append(records)
        all_truth.append(np.array(truth))
    return lab, lidar, all_records, all_truth


def read_settings(path=PROTOCOL):
    return json.loads(path.read_text(encoding='utf-8'))
