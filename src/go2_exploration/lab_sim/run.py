"""Command line entry point for the cardboard-maze experiment suite."""

import argparse
import csv
import hashlib
import json
from pathlib import Path
import platform
import subprocess
import sys

import numpy as np
import scipy

from .model import PROTOCOL_FILE, occupancy
from .room import read_room_profile
from .simulate import STRATEGIES, Simulation
from .sparse_scan import save_packets


def write_csv(path, rows, fields=None):
    with path.open('w', encoding='utf-8-sig', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields or list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def write_json(path, value):
    path.write_text(json.dumps(value, indent=2, ensure_ascii=False, allow_nan=False) + '\n',
                    encoding='utf-8')


def save_map(folder, name, grid, resolution):
    pgm = np.where(grid == 100, 0, np.where(grid == 0, 254, 205)).astype('uint8')
    header = f'P5\n{grid.shape[1]} {grid.shape[0]}\n255\n'.encode('ascii')
    (folder / f'{name}.pgm').write_bytes(header + np.flipud(pgm).tobytes())
    (folder / f'{name}.yaml').write_text(
        f'image: {name}.pgm\nmode: trinary\nresolution: {resolution}\norigin: [0.0, 0.0, 0.0]\n'
        'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n', encoding='ascii')


def save_trial(folder, sim, metrics):
    folder.mkdir(parents=True)
    write_json(folder / 'metrics.json', metrics)
    write_csv(folder / 'timeseries.csv', sim.timeseries)
    write_csv(folder / 'trajectory.csv', sim.trajectory)
    if sim.sensor_status:
        write_csv(folder / 'lidar_status.csv', sim.sensor_status)
    if sim.raw_lidar:
        save_packets(folder / 'lidar_raw.npz', sim.raw_lidar)
    write_csv(folder / 'goals.csv', sim.events,
              ('time_s', 'robot', 'event', 'goal_col', 'goal_row', 'score', 'source'))
    time_s, robot, x, y, yaw, ranges, hits = zip(*sim.scans)
    np.savez_compressed(folder / 'lidar.npz', angle_rad=sim.lidar.angles, time_s=time_s, robot=robot,
                        x_m=x, y_m=y, yaw_rad=yaw, range_m=np.array(ranges, dtype=np.float32), hit=hits)
    times, grids = zip(*sim.snapshots)
    local_world = occupancy(np.stack([robot.mapping.project() for robot in sim.robots]))
    np.savez_compressed(folder / 'maps.npz', fused_final=sim.grid(), local_world=local_world,
                        local_native=occupancy(np.stack([robot.mapping.evidence for robot in sim.robots])),
                        truth_occupied=sim.lab.occupied, reachable=sim.lab.reachable,
                        snapshot_s=times, fused_snapshots=grids, cell_m=sim.resolution,
                        frame_origin_col_row=[robot.mapping.frame.origin_xy for robot in sim.robots],
                        frame_quarter_turns=[robot.mapping.frame.quarter_turns for robot in sim.robots],
                        native_grid_center=sim.lab.frames[0].center)
    save_map(folder, 'fused', sim.grid(), sim.resolution)
    for i, grid in enumerate(local_world, 1):
        save_map(folder, f'robot_{i}_local_aligned', grid, sim.resolution)


def aggregate(rows):
    groups = {}
    for row in rows:
        key = row['scene'], row['strategy'], row['network']
        groups.setdefault(key, []).append(row)
    output = []
    for (scene, strategy, network), trials in groups.items():
        times = [row['time_to_90_s'] for row in trials if row['time_to_90_s'] is not None]
        coverage = [row['final_coverage'] for row in trials]
        overlap = [row['final_overlap_fraction'] for row in trials if row['final_overlap_fraction'] is not None]
        auc = [row['coverage_auc_fraction'] for row in trials]
        output.append(dict(scene=scene, strategy=strategy, network=network, runs=len(trials),
                           reached_90=len(times), t90_median_s=float(np.median(times)) if times else None,
                           t90_q1_s=float(np.quantile(times, .25)) if times else None,
                           t90_q3_s=float(np.quantile(times, .75)) if times else None,
                           final_coverage_median=float(np.median(coverage)),
                           final_coverage_min=float(min(coverage)),
                           occupied_iou_median=float(np.median([row['final_occupied_iou'] for row in trials])),
                           coverage_auc_median=float(np.median(auc)),
                           overlap_median=float(np.median(overlap)) if overlap else None,
                           distance_median_m=float(np.median([row['distance_m'] for row in trials])),
                           blocked_goals_total=sum(row['goals_blocked'] for row in trials),
                           maps_missed_total=sum(row['maps_missed'] for row in trials)))
    return output


def differences(rows):
    nominal = {(row['scene'], row['strategy'], row['seed']): row for row in rows if row['network'] == 'nominal'}
    output = []
    for trial in rows:
        if trial['strategy'] != 'auction':
            continue
        bases = ('single', 'fixed') if trial['network'] == 'nominal' else ('auction',)
        for strategy in bases:
            base = nominal[trial['scene'], strategy, trial['seed']]
            complete = trial['time_to_90_s'] is not None and base['time_to_90_s'] is not None
            output.append(dict(scene=trial['scene'], seed=trial['seed'], network=trial['network'],
                               reference=strategy, both_reached_90=complete,
                               delta_t90_s=round(trial['time_to_90_s'] - base['time_to_90_s'], 6) if complete else None,
                               delta_final_coverage=trial['final_coverage'] - base['final_coverage'],
                               delta_occupied_iou=trial['final_occupied_iou'] - base['final_occupied_iou']))
    return output


def manifest(protocol_file, seeds, rows):
    source = Path(__file__).resolve().parent
    files = sorted(source.glob('*.py')) + [source.parent / 'scripts' / 'frontiers.py', protocol_file]
    git_dir = source.parents[2]
    revision = subprocess.run(['git', '-C', str(git_dir), 'rev-parse', 'HEAD'],
                              capture_output=True, text=True, check=False)
    tracked = subprocess.run(['git', '-C', str(git_dir), 'status', '--porcelain', '-uno', '--',
                              'src/go2_exploration/lab_sim', 'src/go2_exploration/scripts/frontiers.py'],
                             capture_output=True, text=True, check=False)
    return dict(data_kind='planar_simulation', command=[sys.executable, '-m', __spec__.name, *sys.argv[1:]],
                revision=revision.stdout.strip() or None, changed_tracked_sources=tracked.stdout.splitlines(),
                seeds=seeds, trial_count=len(rows), system=platform.platform(), python=platform.python_version(),
                numpy=np.__version__, scipy=scipy.__version__,
                sources=[dict(name=path.name, sha256=hashlib.sha256(path.read_bytes()).hexdigest()) for path in files])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, required=True, help='New output directory on the experiment drive')
    parser.add_argument('--protocol', type=Path, default=PROTOCOL_FILE)
    parser.add_argument('--room-profile', type=Path, help='Use continuous furnished-room geometry and sensor impairments')
    parser.add_argument('--pilot', action='store_true', help='Run all groups with the separate pilot seed 7')
    args = parser.parse_args()
    root = args.out.resolve()
    if not root.parent.is_dir():
        parser.error('create and verify the destination parent on the experiment drive first')
    root.mkdir(exist_ok=False)
    protocol = json.loads(args.protocol.read_text(encoding='utf-8'))
    if args.room_profile:
        protocol['room'] = read_room_profile(args.room_profile)
    write_json(root / 'protocol.json', protocol)
    seeds = [7] if args.pilot else protocol['seeds']
    groups = [(scene, strategy, False) for scene in protocol['scenes'] for strategy in STRATEGIES]
    groups.append((protocol['outage']['scene'], 'auction', True))
    results = []
    for scene, strategy, outage in groups:
        for seed in seeds:
            sim = Simulation(protocol, scene, strategy, seed, outage)
            metrics = sim.run()
            run_id = f'{scene}__{strategy}__s{seed:02d}__{metrics["network"]}'
            row = dict(run_id=run_id, **metrics)
            save_trial(root / 'runs' / run_id, sim, row)
            results.append(row)
            print(f'{run_id}: {row["status"]}, final coverage {row["final_coverage"]:.1%}', flush=True)
    summary = aggregate(results)
    paired = differences(results)
    write_csv(root / 'trials.csv', results)
    write_csv(root / 'summary.csv', summary)
    write_csv(root / 'paired_differences.csv', paired)
    write_json(root / 'results.json', dict(trials=results, summary=summary, paired=paired))
    provenance = manifest(args.protocol, seeds, results)
    if args.room_profile:
        provenance['room_profile_sha256'] = hashlib.sha256(args.room_profile.read_bytes()).hexdigest()
    write_json(root / 'manifest.json', provenance)


if __name__ == '__main__':
    main()
