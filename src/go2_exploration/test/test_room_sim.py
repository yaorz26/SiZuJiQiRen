import json
from types import SimpleNamespace

import numpy as np

from src.go2_exploration.lab_sim.model import LocalMap, read_protocol
from src.go2_exploration.lab_sim.room import (ROOM_PROFILE, LidarLink, RoomLab, RoomLidar, Surface,
                                             gait_offset, read_room_profile)
from src.go2_exploration.lab_sim.simulate import Simulation
from src.go2_exploration.lab_slam.mapping import Mapper
from src.go2_exploration.lab_slam.records import Observation


def room_settings():
    protocol = read_protocol()
    profile = json.loads(ROOM_PROFILE.read_text(encoding='utf-8'))
    return protocol, profile


def test_analytic_ray_hits_rotated_partition_not_behind_it():
    protocol, profile = room_settings()
    wall = Surface('partition', (2., 0.), (2., .2), np.pi / 2)
    rear = Surface('cabinet', (4., 0.), (.2, 2.))
    lab = SimpleNamespace(surfaces=[wall, rear], resolution=.15)
    lidar = RoomLidar(lab, protocol, profile)
    pose = np.array([[0., 0., 0.], [0., 2., 0.], [0., 0., 0.]])
    dirs = np.array([[1., 0.], [1., 0.], [-1., 0.]])
    distance, _, _ = lidar.raycast(pose, dirs, ())
    np.testing.assert_allclose(distance, [1.9, np.inf, np.inf])


def test_missing_rays_leave_space_unknown_in_both_mapping_pipelines():
    protocol, profile = room_settings()
    lab = RoomLab(protocol, 'branches', profile)
    lidar = RoomLidar(lab, protocol, profile)
    x, y = lab.starts[0]
    pose = np.array([(x+.5)*lab.resolution, (y+.5)*lab.resolution, 0.])
    ranges, hits, _ = lidar.scan_pose(pose, pose, 10.2, np.random.default_rng(4), 0.)
    assert np.isnan(ranges).all() and not hits.any()
    local = LocalMap(lab, lab.frames[0])
    lidar.observe_pose(local, pose, ranges, hits)
    assert not local.evidence.any()
    mapper = Mapper(lidar.angles, lab.resolution)
    mapper.update(Observation(np.zeros(3), ranges, hits), pose)
    assert not mapper.grid.any()
    ranges[0] = lidar.maximum
    mapper.update(Observation(np.zeros(3), ranges, hits), pose)
    assert mapper.grid.min() < 0


def test_delayed_snapshot_cannot_overwrite_newer_snapshot():
    protocol, profile = room_settings()
    protocol['room'] = profile
    sim = Simulation(protocol, 'branches', 'auction', 11)
    after = np.ones_like(sim.delivered[0])
    sim.map_queue = [(5, 4, 0, after), (6, 0, 0, np.zeros_like(after))]
    sim.tick = 5
    sim.receive_maps()
    sim.tick = 6
    sim.receive_maps()
    np.testing.assert_array_equal(sim.delivered[0], after)
    assert sim.maps_received == 1 and sim.discarded_stale_maps == 1


def test_lidar_burst_leaves_unknown_and_has_a_recovered_scan():
    protocol, _ = room_settings()
    profile = read_room_profile(ROOM_PROFILE.with_name('gait_room_profile.json'))
    cfg = dict(profile['sensor']['continuity'], earliest_s=1., burst_probability_per_scan=1., duration_s=[1.3, 1.3])
    lab = RoomLab(protocol, 'branches', profile)
    lidar = RoomLidar(lab, protocol, profile)
    link = LidarLink(cfg, np.random.default_rng(11))
    pose = np.array([3.975, .975, 0.])
    noise = np.random.default_rng(4)
    for time, connected in [(0., True), (1.2, False), (1.8, False), (2.4, False), (3., True)]:
        ranges, hits, bias = lidar.scan_pose(pose, pose, time, noise, 0., link=link)
        assert bool(np.isfinite(ranges).any()) == connected
        assert not hits[~np.isfinite(ranges)].any()
        assert bias == link.range_bias and abs(bias) <= cfg['range_limit_m']
        assert abs(link.bearing_bias) <= cfg['bearing_limit_rad']


def test_body_oscillation_rotates_with_direction_and_sweep_catches_an_obstacle():
    protocol, _ = room_settings()
    profile = read_room_profile(ROOM_PROFILE.with_name('gait_room_profile.json'))
    gait = profile['gait']
    along_x, _ = gait_offset(0, 1, 0., gait)
    along_y, _ = gait_offset(1, 1, 0., gait)
    np.testing.assert_allclose(along_y, [-along_x[1], along_x[0]], atol=1e-12)
    assert np.count_nonzero(along_x) == 2
    lab = RoomLab(protocol, 'branches', profile)
    assert not lab.clear_step(np.array([4.85, 2.5]), np.array([6.05, 2.5]), .24, 0.)


def test_clustered_frames_accumulate_and_disconnect_without_filling_unknown():
    protocol, _ = room_settings()
    profile = read_room_profile(ROOM_PROFILE.with_name('sparse_room_profile.json'))
    lab = RoomLab(protocol, 'branches', profile)
    lidar = RoomLidar(lab, protocol, profile)
    cfg = dict(profile['sensor']['continuity'], earliest_s=1., burst_probability_per_scan=1.)
    link = LidarLink(cfg, np.random.default_rng(11))
    pose = np.array([3.975, .975, 0.])
    noise = np.random.default_rng(4)
    ranges, hits, _ = lidar.scan_pose(pose, pose, 0., noise, 0., link=link, attitude=(.025, -.02))
    packet = link.last_packet
    assert len(packet.counts) == 9 and packet.counts.sum() == len(packet.xyz)
    assert packet.counts.min() >= 0 and packet.counts.max() < len(lidar.angles)
    assert packet.roll_pitch_rad == (.025, -.02)
    assert hits.any() and np.isnan(ranges).any()
    ranges, hits, _ = lidar.scan_pose(pose, pose, 1.2, noise, 0., link=link)
    assert not link.last_packet.counts.any() and np.isnan(ranges).all() and not hits.any()
