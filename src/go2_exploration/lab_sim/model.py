"""Grid world, synthetic lidar and occupancy evidence for the lab simulation."""

from dataclasses import dataclass
import json
from pathlib import Path

import numpy as np
from scipy import ndimage


PROTOCOL_FILE = Path(__file__).with_name('protocol.json')
ROTATIONS = np.array([[[1, 0], [0, 1]], [[0, -1], [1, 0]],
                      [[-1, 0], [0, -1]], [[0, 1], [-1, 0]]])


def read_protocol():
    return json.loads(PROTOCOL_FILE.read_text(encoding='utf-8'))


@dataclass(frozen=True)
class Frame:
    """Calibrated transform from a robot's local grid to the lab grid."""

    origin_xy: tuple
    quarter_turns: int
    center: int

    def to_local(self, world_xy):
        return (world_xy - self.origin_xy) @ ROTATIONS[self.quarter_turns] + self.center

    def to_world(self, local_xy):
        return (local_xy - self.center) @ ROTATIONS[self.quarter_turns].T + self.origin_xy


class Lab:
    def __init__(self, protocol, name):
        self.scene = protocol['scenes'][name]
        self.resolution = protocol['cell_m']
        self.width, self.height = protocol['room_cells_xy']
        self.starts = [tuple(position) for position in self.scene['starts_xy']]
        self.cartons = self.carton_origins(protocol['carton_side_cells'])
        self.occupied = np.zeros((self.height, self.width), dtype=bool)
        self.occupied[[0, -1], :] = True
        self.occupied[:, [0, -1]] = True
        for x, y, size in self.cartons:
            self.occupied[y:y + size, x:x + size] = True
        self.yy, self.xx = np.indices(self.occupied.shape)
        self.cells_xy = np.stack((self.xx, self.yy), axis=-1)
        labels, _ = ndimage.label(~self.occupied)
        x, y = self.starts[0]
        self.reachable = (labels == labels[y, x]) & ~self.occupied
        self.safe = ndimage.distance_transform_edt(~self.occupied) * self.resolution >= (
            protocol['robot_radius_m'] + self.resolution / np.sqrt(2))
        if not all(self.safe[y, x] and self.reachable[y, x] for x, y in self.starts):
            raise ValueError(f'Unsafe or disconnected start in {name}')
        self.frames = [Frame(start, angle, max(self.occupied.shape)) for start, angle in
                       zip(self.starts, self.scene['frame_quarter_turns'], strict=True)]

    def carton_origins(self, size):
        cartons = []
        for row in self.scene['carton_rows']:
            x, y = row['first_xy']
            for i in range(row['count']):
                carton_x = x + (i * size if row['axis'] == 'x' else 0)
                carton_y = y + (i * size if row['axis'] == 'y' else 0)
                cartons.append((carton_x, carton_y, size))
        return cartons


class Lidar:
    def __init__(self, lab, protocol):
        self.lab = lab
        self.maximum = protocol['lidar_range_m']
        self.noise_sd = protocol['lidar_noise_sd_m']
        self.angles = np.linspace(-np.pi, np.pi, protocol['lidar_beams'], endpoint=False)
        sample = lab.resolution / 4
        self.distances = np.arange(0, self.maximum + sample / 2, sample)
        ray_dirs = np.stack((np.cos(self.angles), np.sin(self.angles)), axis=-1)
        self.rays = ray_dirs[:, None, :] * self.distances[None, :, None] / lab.resolution

    def scan(self, position, quarter_turns, rng):
        """Sample first wall returns, adding range noise to hits only."""
        rays = self.rays @ ROTATIONS[quarter_turns].T
        cells = np.rint(rays).astype(int) + position
        x, y = cells.transpose(2, 0, 1)
        blocked = self.lab.occupied[np.clip(y, 0, self.lab.height - 1),
                                    np.clip(x, 0, self.lab.width - 1)]
        hit = blocked.any(axis=1)
        measured = self.distances[blocked.argmax(axis=1)]
        noise = rng.normal(0.0, self.noise_sd, len(hit))
        ranges = np.where(hit, np.clip(measured + noise, .05, self.maximum), self.maximum)
        return ranges, hit

    def observe(self, mapping, position, quarter_turns, ranges, hits):
        """Integrate noisy ranges in the robot frame without scene-map access."""
        cells = np.rint(self.rays @ ROTATIONS[quarter_turns].T).astype(int) + position
        margin = np.where(hits, .08, 0.0)
        free = cells[self.distances[None, :] <= (ranges - margin)[:, None]]
        angles = self.angles[hits] + quarter_turns * np.pi / 2
        directions = np.stack((np.cos(angles), np.sin(angles)), axis=-1)
        ends = np.rint(directions * ranges[hits, None] / self.lab.resolution).astype(int) + position
        mapping.integrate(free, ends)


class LocalMap:
    def __init__(self, lab, frame):
        self.frame = frame
        self.evidence = np.zeros((2 * frame.center + 1,) * 2, dtype=np.int16)
        self.project_x, self.project_y = frame.to_local(lab.cells_xy).transpose(2, 0, 1)
        self.inside = np.zeros_like(self.evidence, dtype=bool)
        self.inside[self.project_y, self.project_x] = True

    def integrate(self, free_world, hit_world):
        free_flat = self.indices(free_world)
        hit_flat = self.indices(hit_world)
        free_flat = np.setdiff1d(free_flat, hit_flat, assume_unique=True)
        evidence = self.evidence.ravel()
        evidence[free_flat] = np.maximum(evidence[free_flat] - 1, -10)
        evidence[hit_flat] = np.minimum(evidence[hit_flat] + 3, 10)

    def indices(self, world_xy):
        size = self.evidence.shape[1]
        local = self.frame.to_local(world_xy)
        x, y = local[((local >= 0) & (local < size)).all(axis=1)].T
        inside = self.inside[y, x]
        return np.unique(y[inside] * size + x[inside])

    def project(self):
        return self.evidence[self.project_y, self.project_x]


def occupancy(evidence):
    """Convert signed evidence to ROS-style unknown, free and occupied codes."""
    return np.where(evidence < 0, 0, np.where(evidence > 0, 100, -1)).astype(np.int8)
