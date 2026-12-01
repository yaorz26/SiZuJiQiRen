"""Run one paired-seed experiment and record observations and outcomes."""

from collections import deque
from dataclasses import dataclass, field
import math

import numpy as np

from .model import Lab, Lidar, LocalMap, occupancy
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


class Simulation:
    def __init__(self, protocol, scene, strategy, seed, outage=False):
        if strategy not in STRATEGIES:
            raise ValueError(f'Unknown strategy {strategy}')
        if outage and (strategy != 'auction' or scene != protocol['outage']['scene']):
            raise ValueError('Outage trials require the designated auction scene')
        self.protocol = protocol
        self.lab = Lab(protocol, scene)
        self.strategy = strategy
        self.scene = scene
        self.seed = seed
        self.outage = protocol['outage'] if outage else None
        self.lidar = Lidar(self.lab, protocol)
        self.radius = protocol['robot_radius_m']
        self.step_s = protocol['tick_s']
        self.resolution = self.lab.resolution
        self.tick = 0
        count = 1 if strategy == 'single' else 2
        self.robots = [Robot(i + 1, self.lab.starts[i], frame.quarter_turns,
                             LocalMap(self.lab, frame), np.random.default_rng([seed, i + 1]))
                       for i, frame in enumerate(self.lab.frames[:count])]
        self.delivered = np.zeros((count, *self.lab.occupied.shape), dtype=np.int16)
        self.online = {robot.number: True for robot in self.robots}
        self.events = []
        self.trajectory = []
        self.timeseries = []
        self.scans = []
        self.snapshots = []
        self.maps_received = 0
        self.maps_missed = 0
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
        ranges, hits = self.lidar.scan(robot.position, robot.heading, robot.rng)
        self.lidar.observe(robot.mapping, robot.position, robot.heading, ranges, hits)
        x, y = robot.position
        self.scans.append((self.time, robot.number, (x + .5) * self.resolution,
                           (y + .5) * self.resolution, robot.heading * np.pi / 2, ranges, hits))

    def share_maps(self):
        for robot in self.robots:
            if self.online[robot.number]:
                self.delivered[robot.number - 1] = robot.mapping.project()
                self.maps_received += 1
            else:
                self.maps_missed += 1

    def assign(self, robot, bid, source):
        robot.goal = bid.goal
        robot.route = bid.path
        self.event('assigned', robot, bid.goal, bid.score, source)

    def proposals(self, robot, grid, partition=None):
        robot.cooldown = {goal: expiry for goal, expiry in robot.cooldown.items() if expiry > self.tick}
        peers = [peer.position for peer in self.robots if peer is not robot]
        return eligible_bids(grid, self.resolution, robot.position, self.radius, robot.cooldown,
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
        x, y = robot.route[0]
        other_positions = [peer.position for peer in self.robots if peer is not robot]
        peer_blocked = any(math.dist((x, y), peer) * self.resolution < 2 * self.radius + .06
                           for peer in other_positions)
        if not self.lab.safe[y, x] or peer_blocked:
            robot.static_holds += int(not self.lab.safe[y, x])
            robot.peer_holds += int(peer_blocked)
            robot.blocked += 1
            if robot.blocked >= 3:
                self.clear_goal(robot, 'route_blocked')
            return
        nx, ny = robot.route.popleft()
        robot.heading = TURN[nx - robot.position[0], ny - robot.position[1]]
        robot.position = (nx, ny)
        robot.travel_cells += 1
        robot.blocked = 0
        if not robot.route:
            self.clear_goal(robot, 'reached')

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
            distance_m=sum(robot.travel_cells for robot in self.robots) * self.resolution,
            robots_online=sum(self.online.values()), maps_received=self.maps_received,
            maps_missed=self.maps_missed))
        for robot in self.robots:
            x, y = robot.position
            self.trajectory.append(dict(time_s=self.time, robot=robot.number,
                                        x_m=(x + .5) * self.resolution, y_m=(y + .5) * self.resolution,
                                        yaw_rad=robot.heading * np.pi / 2, online=self.online[robot.number]))
        if len(self.robots) == 2:
            separation = math.dist(*(robot.position for robot in self.robots)) * self.resolution
            self.min_separation = min(self.min_separation, separation)

    def run(self):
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
            shared_grid = self.grid()
            if self.tick in snapshot_steps:
                self.snapshots.append((self.time, shared_grid))
            self.record(shared_grid)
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
        return dict(scene=self.scene, strategy=self.strategy, seed=self.seed,
                    network='outage' if self.outage else 'nominal', horizon_s=self.time,
                    status='reached_90' if target_s is not None else 'below_90_at_limit',
                    time_to_90_s=target_s, final_coverage=last['coverage'],
                    final_free_recall=last['free_recall'], final_occupied_iou=last['occupied_iou'],
                    coverage_auc_fraction=coverage_auc / (len(self.timeseries) - 1),
                    final_overlap_fraction=last['overlap_fraction'], distance_m=last['distance_m'],
                    robot_1_distance_m=self.robots[0].travel_cells * self.resolution,
                    robot_2_distance_m=(self.robots[1].travel_cells * self.resolution
                                        if len(self.robots) == 2 else None),
                    min_separation_m=self.min_separation if len(self.robots) == 2 else None,
                    goals_assigned=sum(e['event'] == 'assigned' for e in self.events),
                    goals_reached=sum(e['event'] == 'reached' for e in self.events),
                    goals_blocked=sum(e['event'] == 'route_blocked' for e in self.events),
                    static_holds=sum(robot.static_holds for robot in self.robots),
                    peer_holds=sum(robot.peer_holds for robot in self.robots),
                    maps_received=self.maps_received, maps_missed=self.maps_missed,
                    final_local_fused_coverage=float(latest_local_coverage / self.lab.reachable.sum()))
