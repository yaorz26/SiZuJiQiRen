"""Extract planar frame counts from two existing Go2 rosbag2 SQLite recordings."""

import argparse
import hashlib
from pathlib import Path
import sqlite3

import numpy as np

from .run import write_json


TOPIC = '/utlidar/cloud_base'


def extract(path):
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py.point_cloud2 import read_points

    point_counts, sector_counts = [], []
    with sqlite3.connect(path.resolve().as_uri() + '?mode=ro', uri=True) as bag:
        rows = bag.execute('SELECT data FROM messages JOIN topics ON messages.topic_id = topics.id '
                           'WHERE topics.name = ? ORDER BY messages.timestamp, messages.id', (TOPIC,))
        for (data,) in rows:
            cloud = deserialize_message(data, PointCloud2)
            if cloud.header.frame_id != 'base_link':
                raise ValueError(f'Unexpected cloud frame {cloud.header.frame_id!r} in {path}')
            xyz = read_points(cloud, field_names=('x', 'y', 'z'), skip_nans=True)
            x, y, z = (xyz[k] for k in ('x', 'y', 'z'))
            radius = np.hypot(x, y)
            keep = (.20 <= radius) & (radius <= 2.40) & (-.2 <= z) & (z <= 1.)
            azimuth = np.floor(np.rad2deg(np.arctan2(y[keep], x[keep])) / 5).astype(int) % 72
            point_counts.append(int(keep.sum()))
            sector_counts.append(len(np.unique(azimuth)))
    if not point_counts:
        raise ValueError(f'No {TOPIC} messages in {path}')
    return np.array(point_counts), np.array(sector_counts)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('static', type=Path)
    parser.add_argument('moving', type=Path)
    parser.add_argument('out', type=Path)
    args = parser.parse_args()
    arrays, inputs = {}, {}
    for key, path in (('static', args.static), ('moving', args.moving)):
        points, sectors = extract(path)
        arrays[f'{key}_per_frame_return_count'] = points
        arrays[f'{key}_per_frame_sector_count'] = sectors
        digest = hashlib.sha256()
        with path.open('rb') as stream:
            for chunk in iter(lambda: stream.read(1024**2), b''):
                digest.update(chunk)
        inputs[key] = dict(file=str(path), sha256=digest.hexdigest(), frames=len(points))
    with args.out.open('xb') as stream:
        np.savez_compressed(stream, **arrays)
    write_json(args.out.with_suffix('.json'), dict(topic=TOPIC, frame='base_link', range_m=[.20, 2.40],
                                                 height_m=[-.20, 1.], sector_width_degrees=5, inputs=inputs))


if __name__ == '__main__':
    main()
