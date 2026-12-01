"""Run and archive two-peer SLAM, inter-robot loop and outage comparisons."""

import argparse
import hashlib
from pathlib import Path
import platform
import subprocess
import sys

import numpy as np
import scipy

from ..lab_sim.model import occupancy
from ..lab_sim.room import read_room_profile
from ..lab_sim.run import write_csv, write_json
from ..lab_sim.sparse_scan import save_packets
from .experiment import collect, measure, variant
from .mapping import Mapper, render
from .records import capture, PROTOCOL, read_settings
from .se2 import between, transform


def map_data(records, lidar, lab, truth, local, final):
    cell = lab.resolution
    canvas = Mapper(lidar.angles, cell)
    center = truth[0][0]
    lower = canvas.origin
    shape = canvas.grid.shape
    yy, xx = np.indices(shape)
    samples = lower + (np.stack((xx, yy), axis=-1) + .5) * cell
    x, y = np.floor(transform(center, samples) / cell).astype(int).transpose(2, 0, 1)
    inside = (x >= 0) & (x < lab.width) & (y >= 0) & (y < lab.height)
    reference = np.full(shape, -1, dtype=np.int8)
    reference[inside] = np.where(lab.occupied[y[inside], x[inside]], 100, 0)
    angles = lidar.angles
    out = dict(cell_m=cell, origin_xy=lower, reference=reference)
    for i, (obs, poses) in enumerate(zip(records, local, strict=True), 1):
        out[f'local_{i}'] = occupancy(render(obs, poses, angles, cell).grid)
    if final is not None:
        first, second = [render(obs, poses, angles, cell).grid for obs, poses in zip(records, final, strict=True)]
        out.update(aligned_1=occupancy(first), aligned_2=occupancy(second), merged=occupancy(first + second))
    return out


def map_scores(maps):
    if 'merged' not in maps:
        return dict(map_free_coverage=None, map_occupied_iou=None)
    reference = maps['reference']
    grid = maps['merged']
    reference_wall = reference == 100
    predicted_wall = grid == 100
    return dict(map_free_coverage=float(((grid >= 0) & (reference == 0)).sum() / (reference == 0).sum()),
                map_occupied_iou=float((reference_wall & predicted_wall).sum() / (reference_wall | predicted_wall).sum()))


def save_inputs(folder, lidar, streams, truth, odometry, local, sensor_status=False, period=.6):
    data = dict(angles_rad=lidar.angles)
    raw = []
    for index, observations in enumerate(streams, 1):
        data[f'r{index}_increments'] = np.array([row.increment for row in observations])
        data[f'r{index}_ranges'] = np.array([row.ranges for row in observations])
        data[f'r{index}_returns'] = np.array([row.returns for row in observations])
        data[f'r{index}_truth'] = truth[index - 1]
        data[f'r{index}_odometry'] = odometry[index - 1]
        data[f'r{index}_local'] = local[index - 1]
        if sensor_status:
            for field in ('sensor_online', 'range_bias_m', 'bearing_bias_rad'):
                data[f'r{index}_{field}'] = np.array([getattr(row, field) for row in observations])
        raw.extend((i * period, index, row.sensor_online, row.packet)
                   for i, row in enumerate(observations) if row.packet is not None)
    np.savez_compressed(folder / 'observations.npz', **data)
    if raw:
        save_packets(folder / 'lidar_raw.npz', raw)


def save_variant(folder, metrics, matches, choice, maps, truth):
    folder.mkdir()
    write_json(folder / 'metrics.json', metrics)
    write_csv(folder / 'matches.csv', matches)
    write_csv(folder / 'messages.csv', choice['messages'])
    write_csv(folder / 'observations.csv', choice['observation_trace'])
    write_csv(folder / 'optimization.csv', choice['accepted_boundary'],
              ('round', 'step', 'online', 'boundary_rmse_m', 'boundary_yaw_rmse_deg'))
    np.savez_compressed(folder / 'maps.npz', **maps)
    np.savez_compressed(folder / 'estimates.npz', r1=choice['estimates'][0], r2=choice['estimates'][1],
                        r1_reference=between(truth[0][0], truth[0]), r2_reference=between(truth[0][0], truth[1]),
                        accepted_pairs=np.array([item.pair for item in choice['chosen']], dtype=int).reshape(-1, 2))


def aggregate(rows):
    summaries = []
    for scene, mode in dict.fromkeys((row['scene'], row['mode']) for row in rows):
        group = [row for row in rows if (row['scene'], row['mode']) == (scene, mode)]

        def median(field):
            values = [row[field] for row in group if row[field] is not None]
            return float(np.median(values)) if values else None

        summaries.append(dict(scene=scene, mode=mode, runs=len(group),
                              aligned_runs=sum(row['accepted_edges'] > 0 for row in group),
                              correct_edges=sum(row['correct_edges'] for row in group),
                              false_edges=sum(row['false_edges'] for row in group),
                              r1_odom_ate_median_m=median('r1_odom_ate_m'), r2_odom_ate_median_m=median('r2_odom_ate_m'),
                              r1_local_ate_median_m=median('r1_local_ate_m'), r2_local_ate_median_m=median('r2_local_ate_m'),
                              r1_final_ate_median_m=median('r1_final_ate_m'), r2_final_ate_median_m=median('r2_final_ate_m'),
                              r2_first_pose_median_m=median('r2_first_pose_error_m'),
                              r2_first_pose_median_deg=median('r2_first_pose_error_deg'),
                              map_occupied_iou_median=median('map_occupied_iou'),
                              map_free_coverage_median=median('map_free_coverage'),
                              accepted_round_median=median('accepted_round'),
                              supporting_pairs_median=median('supporting_pairs'), minor_span_median_m=median('minor_span_m')))
    return summaries


def provenance(settings, seeds, count):
    folder = Path(__file__).resolve().parent
    paths = sorted(folder.glob('*.py')) + [settings]
    paths.extend(folder.parent / 'lab_sim' / name for name in ('model.py', 'protocol.json', 'run.py', 'room.py', 'sparse_scan.py'))
    revision = subprocess.check_output(['git', 'rev-parse', 'HEAD'], text=True).strip()
    return dict(kind='simulation_with_scripted_trajectories', revision=revision, seeds=seeds, trials=count,
                command=[sys.executable, '-m', __spec__.name, *sys.argv[1:]], system=platform.platform(),
                python=platform.python_version(), numpy=np.__version__, scipy=scipy.__version__,
                sources=[dict(file=str(path.resolve().relative_to(folder.parents[2]))
                              if path.resolve().is_relative_to(folder.parents[2]) else str(path.resolve()),
                              sha256=hashlib.sha256(path.read_bytes()).hexdigest()) for path in paths])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--protocol', type=Path, default=PROTOCOL)
    parser.add_argument('--room-profile', type=Path)
    parser.add_argument('--pilot', action='store_true')
    args = parser.parse_args()
    root = args.out.resolve()
    if not root.parent.is_dir():
        parser.error('choose an existing parent on the experiment drive')
    root.mkdir(exist_ok=False)
    cfg = read_settings(args.protocol)
    if args.room_profile:
        cfg['room'] = read_room_profile(args.room_profile)
    write_json(root / 'protocol.json', cfg)
    seeds = [7] if args.pilot else cfg['seeds']
    using_link = bool(cfg.get('room', {}).get('sensor', {}).get('continuity'))
    trials = []
    for scene in cfg['routes']:
        for seed in seeds:
            folder = root / 'runs' / f'{scene}__s{seed:02d}'
            folder.mkdir(parents=True)
            lab, lidar, records, truth = capture(cfg, scene, seed)
            peers, local, progression = collect(records, lidar, cfg, lab.resolution)
            odometry = [np.array(peer.odometry) for peer in peers]
            save_inputs(folder, lidar, records, truth, odometry, local, using_link, cfg['scan_period_s'])
            cache = []
            cases = ('single', 'vote', 'outage') if scene == 'revisit' else ('single', 'vote')
            for mode in cases:
                choice = variant(peers, local, progression, cfg, mode, cache)
                metrics, matches = measure(choice, truth, odometry, local, cfg)
                final = choice['estimates'] if choice['chosen'] else None
                maps = map_data(records, lidar, lab, truth, local, final)
                row = dict(run=f'{folder.name}/{mode}', scene=scene, seed=seed, **metrics, **map_scores(maps))
                if args.room_profile:
                    ranges = np.array([scan.ranges for stream in records for scan in stream])
                    row.update(missing_beam_fraction=float(np.isnan(ranges).mean()),
                               missed_scans=int(np.isnan(ranges).all(axis=1).sum()))
                if using_link:
                    samples = [scan for stream in records for scan in stream]
                    row.update(lidar_offline_scans=sum(not scan.sensor_online for scan in samples),
                               max_range_drift_m=max(abs(scan.range_bias_m) for scan in samples),
                               max_bearing_drift_deg=float(np.rad2deg(max(abs(scan.bearing_bias_rad)
                                                                          for scan in samples))))
                save_variant(folder / mode, row, matches, choice, maps, truth)
                trials.append(row)
                print(f'{row["run"]}: {row["correct_edges"]} correct / {row["false_edges"]} false loop(s), '
                      f'R2 ATE {row["r2_final_ate_m"]}', flush=True)
    summary = aggregate(trials)
    write_csv(root / 'trials.csv', trials)
    write_csv(root / 'summary.csv', summary)
    write_json(root / 'results.json', dict(trials=trials, summary=summary))
    manifest = provenance(args.protocol, seeds, len(trials))
    if args.room_profile:
        manifest['room_profile_sha256'] = hashlib.sha256(args.room_profile.read_bytes()).hexdigest()
    write_json(root / 'manifest.json', manifest)


if __name__ == '__main__':
    main()
