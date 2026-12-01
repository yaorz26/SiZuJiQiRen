"""Extract a stationary Go2 PointCloud2 window from a historical SQLite bag."""

import argparse
import hashlib
import json
from pathlib import Path
import sqlite3

import numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2

from .analyze_stationary_icp import read_points


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path, help='Closed .db3 file')
    parser.add_argument('out', type=Path, help='Existing experiment folder for the derived data')
    parser.add_argument('--start-s', default=10.0, type=float)
    parser.add_argument('--duration-s', default=.60, type=float)
    args = parser.parse_args()
    if args.start_s < 0 or args.duration_s <= 0:
        parser.error('invalid time window')
    bag = args.bag.resolve(strict=True)
    wal = bag.with_name(bag.name + '-wal')
    if wal.exists() and wal.stat().st_size:
        parser.error('the historical SQLite bag still has a nonempty WAL')

    topic = '/utlidar/cloud_base'
    with sqlite3.connect(bag.as_uri() + '?mode=ro&immutable=1', uri=True) as connection:
        topic_id, message_type = connection.execute('SELECT id, type FROM topics WHERE name=?', (topic,)).fetchone()
        if message_type != 'sensor_msgs/msg/PointCloud2':
            raise ValueError(f'Unexpected message type: {message_type}')
        origin = connection.execute('SELECT min(timestamp) FROM messages WHERE topic_id=?', (topic_id,)).fetchone()[0]
        start = origin + round(args.start_s * 1e9)
        stop = start + round(args.duration_s * 1e9)
        records = connection.execute('SELECT timestamp, data FROM messages WHERE topic_id=? '
                                     'AND timestamp>=? AND timestamp<? ORDER BY timestamp', (topic_id, start, stop)).fetchall()
    if not records:
        raise ValueError('No point cloud messages in the requested window')

    clouds = []
    frame_ids = set()
    for _, data in records:
        message = deserialize_message(data, PointCloud2)
        clouds.append(read_points(message))
        frame_ids.add(message.header.frame_id)
    if len(frame_ids) != 1:
        raise ValueError(f'Inconsistent frame IDs: {sorted(frame_ids)}')
    points = np.concatenate(clouds)
    horizontal_range = np.hypot(points[:, 0], points[:, 1])
    keep = ((horizontal_range >= .20) & (horizontal_range <= 5.)
            & (points[:, 2] >= -.20) & (points[:, 2] <= 1.0))
    selected = points[keep]
    if not len(selected):
        raise ValueError('No points remain after the documented slice')
    digest = hashlib.sha256()
    with bag.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(block)
    np.savez_compressed(args.out / 'field_cloud.npz', xyz_m=selected)
    metadata = dict(data_kind='historical_single_go2_pointcloud', bag=str(bag), bag_sha256=digest.hexdigest(),
                    topic=topic, frame_id=frame_ids.pop(), window_start_s=args.start_s,
                    window_duration_s=args.duration_s, frames=len(records), finite_points=len(points),
                    selected_points=len(selected), z_range_m=[-.20, 1.], horizontal_range_m=[.20, 5.])
    (args.out / 'field_cloud.json').write_text(json.dumps(metadata, indent=2) + '\n', encoding='utf-8')
    print(json.dumps(metadata))


if __name__ == '__main__':
    main()
