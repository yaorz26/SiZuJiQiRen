"""Run one paired-seed experiment and record observations and outcomes."""

from collections import deque
from dataclasses import dataclass, field
import math

import numpy as np

from .model import Lab, Lidar, LocalMap, occupancy
from .room import LidarLink, RoomLab, RoomLidar, gait_offset, obstructed
from .sparse_scan import attitude_at_step
from .strategy import eligible_bids


STRATEGIES = ('single', 'fixed', 'auction')
TURN = {(1, 0): 0, (0, 1): 1, (-1, 0): 2, (0, -1): 3}


@dataclass
class Robot:
    number: int
    position: tuple
    heading: int
    mapping: LocalMap
    rng: np.random.Generator
    route: deque = field(default_factory=deque)
    goal: tuple | None = None
    cooldown: dict = field(default_factory=dict)
    blocked: int = 0
    travel_cells: int = 0
    static_holds: int = 0
    peer_holds: int = 0
    previous_scan: np.ndarray | None = None
    bearing: float = 0.
    range_bias: float = 0.
    pose_error: np.ndarray = field(default_factory=lambda: np.zeros(3))
    route_position: tuple | None = None
    lidar_link: LidarLink | None = None
    gait_phase: float = 0.
    body_offset: np.ndarray = field(default_factory=lambda: np.zeros(2))
    body_yaw: float = 0.
    travel_m: float = 0.


class Simulation:
    def __init__(self, protocol, scene, strategy, seed, outage=False):
        if strategy not in STRATEGIES:
            raise ValueError(f'Unknown strategy {strategy}')
        if outage and (strategy != 'auction' or scene != protocol['outage']['scene']):
            raise ValueError('Outage trials require the designated auction scene')
        self.protocol = protocol
        self.room = protocol.get('room')
        self.gait = self.room.get('gait') if self.room else None
        continuity = self.room['sensor'].get('continuity') if self.room else None
        self.lab = RoomLab(protocol, scene, self.room) if self.room else Lab(protocol, scene)
        self.strategy = strategy
        self.scene = scene
        self.seed = seed
        self.outage = protocol['outage'] if outage else None
        self.lidar = RoomLidar(self.lab, protocol, self.room) if self.room else Lidar(self.lab, protocol)
        self.radius = protocol['robot_radius_m']
        self.step_s = protocol['tick_s']
        self.resolution = self.lab.resolution
        self.tick = 0
        count = 1 if strategy == 'single' else 2
        self.robots = [Robot(i + 1, self.lab.starts[i], frame.quarter_turns,
                             LocalMap(self.lab, frame), np.random.default_rng([seed, i + 1]))
                       for i, frame in enumerate(self.lab.frames[:count])]
        for robot in self.robots:
            robot.bearing = robot.heading * np.pi / 2
            if self.gait:
                robot.gait_phase = np.random.default_rng([seed, robot.number, 39]).uniform(-np.pi, np.pi)
            if continuity:
                robot.lidar_link = LidarLink(continuity, np.random.default_rng([seed, robot.number, 40]))
                if self.lidar.cluster:
                    robot.lidar_link.scan_phase = robot.gait_phase
        self.link_rngs = [np.random.default_rng([seed, robot.number, 37]) for robot in self.robots]
        self.movement_rngs = [np.random.default_rng([seed, robot.number, 38]) for robot in self.robots]
        self.delivered = np.zeros((count, *self.lab.occupied.shape), dtype=np.int16)
        self.online = {robot.number: True for robot in self.robots}
        self.events = []
        self.trajectory = []
        self.timeseries = []
        self.scans = []
        self.sensor_status = []
        self.raw_lidar = []
        self.snapshots = []
        self.maps_received = 0
        self.maps_missed = 0
        self.map_queue = []
        self.last_map_tick = [-1] * count
        self.discarded_stale_maps = 0
        self.motion_stalls = 0
        self.min_separation = math.inf

    @property
    def time(self):
        return round(self.tick * self.step_s, 6)

    def grid(self):
        return occupancy(self.delivered.sum(axis=0))

    def event(self, kind, robot, goal=None, score=None, source=None):
        x, y = goal if goal is not None else (None, None)
        self.events.append(dict(time_s=self.time, robot=robot.number, event=kind, goal_col=x,
                                goal_row=y, score=score, source=source))

    def clear_goal(self, robot, kind):
        if robot.goal is not None:
            self.event(kind, robot, robot.goal)
            if kind != 'released_disconnect':
                robot.cooldown[robot.goal] = self.tick + (28 if kind == 'reached' else 16)
        robot.goal = None
        robot.route.clear()
        robot.blocked = 0

    def update_link(self):
        if self.outage is None:
            return
        robot = self.robots[self.outage['robot'] - 1]
        if self.tick == self.outage['start_tick']:
            self.online[robot.number] = False
            self.event('link_down', robot)
            self.clear_goal(robot, 'released_disconnect')
        elif self.tick == self.outage['end_tick']:
            self.online[robot.number] = True
            self.event('link_up', robot)
            self.clear_goal(robot, 'released_reconnect')

    def sample(self, robot):
        pose = np.r_[self.position_m(robot), robot.bearing + robot.body_yaw]
        if self.room:
            previous = robot.previous_scan if robot.previous_scan is not None else pose
            peer_centers = [self.position_m(peer) for peer in self.robots if peer is not robot]
            obstacles = self.lab.moving_obstacles(self.time, peer_centers)
            attitude = attitude_at_step(robot.gait_phase, robot.travel_cells, self.gait) if self.lidar.cluster else (0., 0.)
            ranges, hits, robot.range_bias = self.lidar.scan_pose(pose, previous, self.time, robot.rng,
                                                                 robot.range_bias, obstacles, robot.lidar_link,
                                                                 interval=self.step_s * self.protocol['scan_period_ticks'],
                                                                 attitude=attitude)
            self.lidar.observe_pose(robot.mapping, pose + robot.pose_error, ranges, hits)
            robot.previous_scan = pose
        else:
            ranges, hits = self.lidar.scan(robot.position, robot.heading, robot.rng)
            self.lidar.observe(robot.mapping, robot.position, robot.heading, ranges, hits)
        self.scans.append((self.time, robot.number, *pose, ranges, hits))
        if robot.lidar_link is not None:
            if robot.lidar_link.last_packet is not None:
                self.raw_lidar.append((self.time, robot.number, robot.lidar_link.until_s is None,
                                       robot.lidar_link.last_packet))
            self.sensor_status.append(dict(time_s=self.time, robot=robot.number,
                                           online=robot.lidar_link.until_s is None,
                                           range_bias_m=robot.lidar_link.range_bias,
                                           bearing_bias_rad=robot.lidar_link.bearing_bias,
                                           valid_beams=int(np.isfinite(ranges).sum())))

    def position_m(self, robot):
        return (np.array(robot.position) + .5) * self.resolution + robot.body_offset

    def share_maps(self):
        for robot in self.robots:
            if self.online[robot.number]:
                index = robot.number - 1
                if self.room and len(self.robots) > 1:
                    cfg = self.room['link']
                    rng = self.link_rngs[index]
                    if rng.random() < cfg['drop_probability']:
                        self.maps_missed += 1
                    else:
                        delay = int(rng.integers(0, cfg['delay_max_ticks'] + 1))
                        self.map_queue.append((self.tick + delay, self.tick, index, robot.mapping.project()))
                else:
                    self.delivered[index] = robot.mapping.project()
                    self.maps_received += 1
            else:
                self.maps_missed += 1

    def receive_maps(self):
        pending = []
        for arrive, sent, index, grid in self.map_queue:
            if not self.online[index + 1]:
                self.maps_missed += 1
            elif arrive > self.tick:
                pending.append((arrive, sent, index, grid))
            elif sent <= self.last_map_tick[index]:
                self.discarded_stale_maps += 1
            else:
                self.last_map_tick[index] = sent
                self.delivered[index] = grid
                self.maps_received += 1
        self.map_queue = pending

    def estimated_cell(self, robot):
        correction = np.rint((robot.pose_error[:2] + robot.body_offset) / self.resolution).astype(int)
        cell = np.clip(np.array(robot.position) + correction, (0, 0), (self.lab.width - 1, self.lab.height - 1))
        return tuple(cell)

    def assign(self, robot, bid, source):
        robot.goal = bid.goal
        robot.route = bid.path
        robot.route_position = self.estimated_cell(robot)
        self.event('assigned', robot, bid.goal, bid.score, source)

    def proposals(self, robot, grid, partition=None):
        robot.cooldown = {goal: expiry for goal, expiry in robot.cooldown.items() if expiry > self.tick}
        peers = [self.estimated_cell(peer) for peer in self.robots if peer is not robot]
        return eligible_bids(grid, self.resolution, self.estimated_cell(robot), self.radius, robot.cooldown,
                             peers[0] if peers else None, partition)

    def schedule(self, shared_grid):
        team_bids = []
        for robot in self.robots:
            if robot.route:
                continue
            if not self.online[robot.number]:
                bids = self.proposals(robot, occupancy(robot.mapping.project()))
                if bids:
                    self.assign(robot, bids[0], 'local_fallback')
            else:
                partition = robot.number - 1 if self.strategy == 'fixed' else None
                team_bids.extend((bid, robot) for bid in self.proposals(robot, shared_grid, partition))

        team_bids.sort(key=lambda candidate: (-candidate[0].score, candidate[1].number))
        for bid, robot in team_bids:
            if robot.goal is not None:
                continue
            too_close = any(peer.goal is not None and self.online[peer.number]
                            and math.dist(bid.goal, peer.goal) * self.resolution < .90
                            for peer in self.robots if peer is not robot)
            if not too_close:
                self.assign(robot, bid, self.strategy)

    def move(self, robot):
        if not robot.route:
            return
        desired = robot.route[0]
        step = tuple(b - a for a, b in zip(robot.route_position, desired, strict=True))
        x, y = (a + b for a, b in zip(robot.position, step, strict=True))
        heading = TURN[step]
        if self.room:
            cfg = self.room['navigation']
            diff = (heading * np.pi / 2 - robot.bearing + np.pi) % (2 * np.pi) - np.pi
            robot.bearing += float(np.clip(diff, -cfg['yaw_step_rad'], cfg['yaw_step_rad']))
            if abs(diff) > cfg['yaw_step_rad']:
                return
            rng = self.movement_rngs[robot.number - 1]
            if rng.random() < cfg['stall_probability']:
                self.motion_stalls += 1
                return
        safe = 0 <= x < self.lab.width and 0 <= y < self.lab.height and self.lab.safe[y, x]
        point = (np.array([x, y]) + .5) * self.resolution
        if self.gait:
            offset, yaw = gait_offset(heading, robot.travel_cells + 1, robot.gait_phase, self.gait)
            start, target = self.position_m(robot), point + offset
            safe = safe and self.lab.clear_step(start, target, self.radius, self.time)
            segment = target - start
            peer_blocked = False
            for peer in self.robots:
                if peer is robot:
                    continue
                delta = self.position_m(peer) - start
                closest = float(np.clip(delta @ segment / max(segment @ segment, 1e-12), 0., 1.))
                peer_blocked |= np.linalg.norm(delta - closest * segment) < 2 * self.radius + .06
        else:
            other_positions = [peer.position for peer in self.robots if peer is not robot]
            peer_blocked = any(math.dist((x, y), peer) * self.resolution < 2 * self.radius + .06
                               for peer in other_positions)
            if safe and self.room:
                safe = not obstructed(self.lab.moving_obstacles(self.time), point, self.radius)
        if not safe or peer_blocked:
            robot.static_holds += int(not safe)
            robot.peer_holds += int(peer_blocked)
            robot.blocked += 1
            if robot.blocked >= 3:
                self.clear_goal(robot, 'route_blocked')
            return
        robot.route_position = robot.route.popleft()
        robot.heading = heading
        robot.bearing = robot.bearing if self.room else heading * np.pi / 2
        robot.position = (x, y)
        if self.gait:
            robot.body_offset, robot.body_yaw = offset, yaw
            robot.travel_m += float(np.linalg.norm(segment))
        if self.room:
            sigmas = [cfg['pose_step_m'], cfg['pose_step_m'], cfg['yaw_step_error_rad']]
            robot.pose_error = cfg['pose_memory'] * robot.pose_error + rng.normal(0., sigmas)
        robot.travel_cells += 1
        robot.blocked = 0
        if not robot.route:
            self.clear_goal(robot, 'reached')

    def distance(self, robot):
        return robot.travel_m if self.gait else robot.travel_cells * self.resolution

    def record(self, shared_grid):
        covered = (shared_grid >= 0) & self.lab.reachable
        classified_free = (shared_grid == 0) & self.lab.reachable
        known_reference_free = (self.delivered != 0) & self.lab.reachable
        known_any = np.any(known_reference_free, axis=0).sum()
        overlap = np.all(known_reference_free, axis=0).sum() if len(self.robots) == 2 else None
        truth = self.lab.occupied
        estimated = shared_grid == 100
        self.timeseries.append(dict(
            time_s=self.time, coverage=float(covered.sum() / self.lab.reachable.sum()),
            free_recall=float(classified_free.sum() / self.lab.reachable.sum()),
            occupied_iou=float((estimated & truth).sum() / (estimated | truth).sum()),
            overlap_fraction=float(overlap / known_any) if overlap is not None and known_any else None,
            distance_m=(sum(self.distance(robot) for robot in self.robots) if self.gait
                        else sum(robot.travel_cells for robot in self.robots) * self.resolution),
            robots_online=sum(self.online.values()), maps_received=self.maps_received,
            maps_missed=self.maps_missed))
        for robot in self.robots:
            x, y = self.position_m(robot)
            bearing = robot.bearing + robot.body_yaw
            gait = {}
            if self.gait:
                nominal = (np.array(robot.position) + .5) * self.resolution
                angle = robot.heading * np.pi / 2
                gait = dict(nominal_x_m=nominal[0], nominal_y_m=nominal[1],
                            lateral_offset_m=float(robot.body_offset @ [-np.sin(angle), np.cos(angle)]))
            self.trajectory.append(dict(time_s=self.time, robot=robot.number,
                                        x_m=x, y_m=y, yaw_rad=bearing, online=self.online[robot.number],
                                        **(dict(estimated_x_m=x + robot.pose_error[0],
                                                estimated_y_m=y + robot.pose_error[1],
                                                estimated_yaw_rad=bearing+robot.pose_error[2]) if self.room else {}),
                                        **gait))
        if len(self.robots) == 2:
            separation = (math.dist(*(self.position_m(robot) for robot in self.robots)) if self.gait else
                          math.dist(*(robot.position for robot in self.robots)) * self.resolution)
            self.min_separation = min(self.min_separation, separation)

    def run(self, on_map=None):
        duration = self.protocol['duration_ticks']
        snapshot_steps = {0, duration // 3, 2 * duration // 3, duration}
        for self.tick in range(duration + 1):
            self.update_link()
            if self.tick:
                first = self.tick % len(self.robots)
                for robot in self.robots[first:] + self.robots[:first]:
                    self.move(robot)
            if self.tick % self.protocol['scan_period_ticks'] == 0:
                for robot in self.robots:
                    self.sample(robot)
            if self.tick % self.protocol['share_period_ticks'] == 0 or (
                    self.outage and self.tick == self.outage['end_tick']):
                self.share_maps()
            if self.room:
                self.receive_maps()
            shared_grid = self.grid()
            if self.tick in snapshot_steps:
                self.snapshots.append((self.time, shared_grid))
            self.record(shared_grid)
            if on_map is not None:
                on_map(self.tick, shared_grid)
            if self.tick < duration and self.tick % 2 == 0:
                self.schedule(shared_grid)
        return self.metrics()

    def metrics(self):
        last = self.timeseries[-1]
        target = self.protocol['target_fraction']
        target_s = next((row['time_s'] for row in self.timeseries if row['coverage'] >= target), None)
        coverage_auc = sum((earlier['coverage'] + later['coverage']) / 2
                           for earlier, later in zip(self.timeseries, self.timeseries[1:]))
        latest_local_maps = sum(robot.mapping.project() for robot in self.robots)
        latest_local_coverage = ((occupancy(latest_local_maps) >= 0) & self.lab.reachable).sum()
        metrics = dict(scene=self.scene, strategy=self.strategy, seed=self.seed,
                    network='outage' if self.outage else 'nominal', horizon_s=self.time,
                    status='reached_90' if target_s is not None else 'below_90_at_limit',
                    time_to_90_s=target_s, final_coverage=last['coverage'],
                    final_free_recall=last['free_recall'], final_occupied_iou=last['occupied_iou'],
                    coverage_auc_fraction=coverage_auc / (len(self.timeseries) - 1),
                    final_overlap_fraction=last['overlap_fraction'], distance_m=last['distance_m'],
                    robot_1_distance_m=self.distance(self.robots[0]),
                    robot_2_distance_m=self.distance(self.robots[1]) if len(self.robots) == 2 else None,
                    min_separation_m=self.min_separation if len(self.robots) == 2 else None,
                    goals_assigned=sum(e['event'] == 'assigned' for e in self.events),
                    goals_reached=sum(e['event'] == 'reached' for e in self.events),
                    goals_blocked=sum(e['event'] == 'route_blocked' for e in self.events),
                    static_holds=sum(robot.static_holds for robot in self.robots),
                    peer_holds=sum(robot.peer_holds for robot in self.robots),
                    maps_received=self.maps_received, maps_missed=self.maps_missed,
                    final_local_fused_coverage=float(latest_local_coverage / self.lab.reachable.sum()))
        if self.room:
            ranges = np.array([scan[-2] for scan in self.scans])
            metrics.update(missing_beam_fraction=float(np.isnan(ranges).mean()),
                           missed_scans=int(np.isnan(ranges).all(axis=1).sum()),
                           stale_maps=self.discarded_stale_maps, pending_maps=len(self.map_queue),
                           motion_stalls=self.motion_stalls)
        if self.sensor_status:
            metrics.update(lidar_offline_scans=sum(not sample['online'] for sample in self.sensor_status),
                           max_range_drift_m=max(abs(sample['range_bias_m']) for sample in self.sensor_status),
                           max_bearing_drift_deg=float(np.rad2deg(max(abs(sample['bearing_bias_rad'])
                                                                    for sample in self.sensor_status))))
        if self.gait:
            metrics['max_lateral_offset_m'] = max(abs(row['lateral_offset_m']) for row in self.trajectory)
        return metrics
