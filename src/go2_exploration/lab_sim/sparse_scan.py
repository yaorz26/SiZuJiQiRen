"""Clustered raw observations and a short-window planar projection."""

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Packet:
    xyz: np.ndarray
    counts: np.ndarray
    offsets_s: np.ndarray
    to_window_end: np.ndarray
    roll_pitch_rad: tuple


def wrap(angle):
    return (angle + np.pi) % (2 * np.pi) - np.pi


def attitude_at_step(phase, steps, cfg):
    cycle = phase + steps * cfg['phase_step_rad']
    return cfg.get('roll_rad', 0.) * np.sin(cycle), cfg.get('pitch_rad', 0.) * np.sin(cycle - .8)


def transform_echoes(xyz, transforms):
    yaw = transforms[:, 2]
    x, y, z = xyz.T
    c, s = np.cos(yaw), np.sin(yaw)
    return np.c_[x*c - y*s + transforms[:, 0], x*s + y*c + transforms[:, 1], z]


def beam_indexes(angles, bearing):
    return np.rint((bearing - angles[0]) * len(angles) / (2*np.pi)).astype(int) % len(angles)


def accumulate(angles, points, transforms, clear, maximum):
    """Project returns and known clear rays; unobserved directions stay unknown."""
    ranges = np.full(len(angles), np.nan)
    hits = np.zeros(len(angles), dtype=bool)
    finite = np.isfinite(points[..., 0])
    frame = np.nonzero(finite)[0]
    if frame.size:
        xy = transform_echoes(points[finite], transforms[frame])[:, :2]
        distance = np.linalg.norm(xy, axis=1)
        inside = (.06 <= distance) & (distance <= maximum)
        indexes = beam_indexes(angles, np.arctan2(xy[inside, 1], xy[inside, 0]))
        nearest = np.full(len(angles), np.inf)
        np.minimum.at(nearest, indexes, distance[inside])
        hits = np.isfinite(nearest)
        ranges[hits] = nearest[hits]
    ranges[~hits & np.isfinite(clear)] = clear[~hits & np.isfinite(clear)]
    return ranges, hits


def save_packets(path, rows):
    """Save concatenated raw echoes, with point offset and pose for each source frame."""
    times, robots, online, packets = zip(*rows, strict=True)
    frame_counts = np.array([len(packet.offsets_s) for packet in packets])
    counts = np.concatenate([packet.counts for packet in packets])
    frame_time = np.concatenate([time + packet.offsets_s for time, packet in zip(times, packets, strict=True)])
    np.savez_compressed(path, xyz_m=np.concatenate([packet.xyz for packet in packets]),
                        offsets=np.r_[0, np.cumsum(counts)], time_s=frame_time,
                        packet_time_s=np.repeat(times, frame_counts), robot=np.repeat(robots, frame_counts),
                        online=np.repeat(online, frame_counts),
                        to_window_end=np.concatenate([packet.to_window_end for packet in packets]),
                        roll_pitch_rad=np.repeat([packet.roll_pitch_rad for packet in packets], frame_counts, axis=0))


def collect_packet(lidar, pose, previous, rng, dynamic, link, interval, attitude, online):
    cfg = lidar.cluster
    angles = lidar.angles
    count = max(1, round(interval / cfg['raw_period_s']))
    offsets = np.linspace(-interval, 0., count + 1)[1:]
    channels = np.deg2rad(cfg['elevations_deg'])
    move = pose - previous
    move[2] = wrap(move[2])
    delta = offsets[:, None] / interval * move
    positions = pose + delta
    c, s = np.cos(pose[2]), np.sin(pose[2])
    dx, dy, dyaw = delta.T * cfg['compensation_fraction']
    transforms = np.c_[c*dx+s*dy, -s*dx+c*dy, dyaw]
    # Stay in neighbouring directions over consecutive raw frames, then migrate around the body.
    phase_steps = cfg['phase_step_rad'] + rng.normal(0., cfg['phase_jitter_rad'], count)
    phase = link.scan_phase + np.cumsum(phase_steps)
    link.scan_phase = wrap(phase[-1])
    first = abs(wrap(angles[None, :] - phase[:, None])) <= cfg['main_half_width_rad']
    second = abs(wrap(angles[None, :] - phase[:, None] - cfg['secondary_offset_rad'])) <= cfg['secondary_half_width_rad']
    sector = (first | second) & (rng.random(first.shape) >= cfg['beam_dropout'])
    frames, beams = np.nonzero(sector)
    clear = np.full(len(angles), np.nan)
    if not online or not len(frames):
        packet = Packet(np.empty((0, 3), np.float32), np.zeros(count, int), offsets, transforms, attitude)
        return (clear, np.zeros(len(angles), dtype=bool)), packet

    body_angle = angles[beams]
    world_angle = body_angle + positions[frames, 2] + link.bearing_bias
    direction = np.c_[np.cos(world_angle), np.sin(world_angle)]
    distance, incidence, albedo, surface = lidar.raycast(positions[frames], direction, dynamic, with_surface=True)
    heights = np.array([cfg['surface_heights_m'][obj.name] for obj in [*lidar.lab.surfaces, *dynamic]])
    floor_height = cfg['body_height_m']
    roll, pitch = attitude
    slope = np.sin(body_angle)*np.tan(roll) - np.cos(body_angle)*np.tan(pitch)
    elevations = channels + rng.normal(0., cfg['elevation_jitter_rad'], (len(frames), len(channels)))
    world_slope = slope[:, None] + np.tan(elevations)
    d = np.minimum(distance, lidar.maximum)[:, None]
    height = floor_height + d * world_slope
    hit = (distance[:, None] <= lidar.maximum) & (height >= 0.) & (height <= heights[surface, None])
    probability = albedo[:, None] - lidar.profile['grazing_loss'] * (1 - incidence[:, None])**2
    hit &= rng.random(hit.shape) < probability
    wall_bias = rng.normal(0., cfg['surface_band_sd_m'], (len(frames), 1))
    noise = rng.normal(0., lidar.profile['range_floor_sd_m'] + lidar.profile['range_sd_per_m']*d, hit.shape)
    r = np.clip(d + link.range_bias + wall_bias + noise, .06, lidar.maximum)
    body_z = r * np.tan(elevations)
    clip = (body_z >= cfg['height_slice_m'][0]) & (body_z <= cfg['height_slice_m'][1])
    returned = np.stack((r*np.cos(body_angle[:, None]), r*np.sin(body_angle[:, None]), body_z), axis=-1)
    sample = np.full((count, len(angles), len(channels), 3), np.nan, dtype=np.float32)
    sample[frames, beams] = np.where((hit & clip)[..., None], returned, np.nan)
    can_clear = (distance > lidar.maximum) & np.any(clip & (height >= 0.), axis=1)
    clear_frames = frames[can_clear]
    corrected_angles = body_angle[can_clear] + transforms[clear_frames, 2]
    known = np.full(len(angles), -np.inf)
    reach = lidar.maximum - np.linalg.norm(transforms[clear_frames, :2], axis=1)
    np.maximum.at(known, beam_indexes(angles, corrected_angles), reach)
    clear[np.isfinite(known)] = known[np.isfinite(known)]
    points = accumulate(angles, sample, transforms, clear, lidar.maximum)
    counts = np.bincount(np.repeat(frames, hit.sum(axis=1)), minlength=count)
    packet = Packet(returned[hit].astype(np.float32), counts, offsets, transforms, attitude)
    return points, packet
