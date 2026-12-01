"""Render selected enhanced-room cases and compare source-frame sparsity."""

import argparse
import json
from pathlib import Path

import numpy as np

from ..lab_slam.mapping import Mapper
from ..lab_slam.records import Observation
from .gait_showcase import data, examples, plot_exploration
from .model import occupancy
from .plots import (MUTED, NORM, OCCUPANCY, ROBOTS, geometry, map_legend, plt, read_rows,
                    save_figure, show_grid, style, trend_axes)
from .room import RoomLab
from .run import write_csv, write_json
from .sparse_scan import transform_echoes


def matching_slice(xyz):
    radius = np.hypot(xyz[:, 0], xyz[:, 1])
    return (.20 <= radius) & (radius <= 2.40) & (-.2 <= xyz[:, 2]) & (xyz[:, 2] <= 1.0)


def frame_distribution(folders):
    points, sectors = [], []
    for folder in folders:
        with np.load(folder / 'lidar_raw.npz') as f:
            offsets = f['offsets']
            xyz = f['xyz_m']
            keep = matching_slice(xyz)
            source = np.repeat(np.arange(len(offsets) - 1), np.diff(offsets))[keep]
            active = f['online'] & (f['packet_time_s'] > 0)
        x, y = xyz[keep, :2].T
        azimuth = np.floor(np.rad2deg(np.arctan2(y, x)) / 5).astype(int) % 72
        unique = np.unique(source * 72 + azimuth) // 72
        points.extend(np.bincount(source, minlength=len(active))[active])
        sectors.extend(np.bincount(unique, minlength=len(active))[active])
    return np.array(points), np.array(sectors)


def profiles(exploration, slam, field, out):
    groups = {}
    if field:
        with np.load(field) as f:
            for key in ('static', 'moving'):
                groups[f'go2_{key}'] = f[f'{key}_per_frame_return_count'], f[f'{key}_per_frame_sector_count']
    for key, root in (('simulation_exploration', exploration), ('simulation_slam', slam)):
        groups[key] = frame_distribution(sorted((root / 'runs').iterdir()))
    levels = [.1, .5, .9]
    rows = []
    for key, (points, sectors) in groups.items():
        p = np.quantile(points, levels)
        s = np.quantile(sectors, levels)
        rows.append(dict(source=key, frames=len(points), points_p10=p[0], points_p50=p[1], points_p90=p[2],
                         sectors_p10=s[0], sectors_p50=s[1], sectors_p90=s[2]))
    write_csv(out / 'lidar_frame_distribution.csv', rows)
    return groups


def cloud_example(folder):
    with np.load(folder / 'lidar_raw.npz') as raw:
        starts = raw['offsets']
        xyz = raw['xyz_m']
        time = raw['packet_time_s']
        allowed = (raw['robot'] == 1) & raw['online'] & (time > 0.)
        chosen_time = time[np.flatnonzero(allowed)[np.argmin(np.abs(time[allowed] - 12.))]]
        indexes = np.flatnonzero(allowed & (time == chosen_time))
        clouds = [xyz[starts[i]:starts[i+1]] for i in indexes]
        clouds = [points[matching_slice(points)] for points in clouds]
        aligned = [transform_echoes(points, raw_pose) for points, raw_pose in
                   zip(clouds, raw['to_window_end'][indexes][:, None, :], strict=True)]
        lengths = np.array(list(map(len, clouds)))
        typical = np.argsort(lengths, kind='stable')[len(lengths)//2]
        return (clouds[typical], np.vstack(aligned), float(raw['time_s'][indexes[typical]]),
                float(chosen_time), len(indexes))


def draw_cloud(ax, xyz, title):
    ax.scatter(xyz[:, 0], xyz[:, 1], s=8, c=ROBOTS[0], edgecolors='none', alpha=.56, zorder=2)
    ax.scatter(0, 0, s=25, marker='+', color=MUTED, zorder=3)
    ax.set(xlim=(-2.5, 2.5), ylim=(-2.5, 2.5), aspect='equal')
    trend_axes(ax, title, '机身 x / m', '机身 y / m')


def fine_map(filename, folder, track, lab, cell):
    estimates = {(float(row['time_s']), int(row['robot'])):
                 [float(row[k]) for k in ('estimated_x_m', 'estimated_y_m', 'estimated_yaw_rad')] for row in track}
    with np.load(folder / 'lidar.npz') as scans:
        mapper = Mapper(scans['angle_rad'], cell)
        fields = ('time_s', 'robot', 'range_m', 'hit')
        for time, robot, ranges, hits in zip(*(scans[k] for k in fields), strict=True):
            mapper.update(Observation(np.zeros(3), ranges, hits), np.array(estimates[time, robot]))
    x, y = np.rint(-mapper.origin / cell).astype(int)
    width, height = np.rint(np.array([lab.width, lab.height]) * lab.resolution / cell).astype(int)
    grid = occupancy(mapper.grid[y:y+height, x:x+width])
    np.savez_compressed(filename, occupancy=grid, cell_m=cell, origin_xy=(0., 0.))
    return grid


def plot_cloud_and_maps(root, row, groups, out):
    folder = root / 'runs' / row['run_id']
    protocol = json.loads((root / 'protocol.json').read_text(encoding='utf-8'))
    lab = RoomLab(protocol, row['scene'], protocol['room'])
    cell = protocol['room']['map_display_cell_m']
    trace = read_rows(folder / 'trajectory.csv')
    single, window, time, end, frames = cloud_example(folder)
    fig, axes = plt.subplots(2, 3, figsize=(14.5, 9.7))
    fig.subplots_adjust(left=.075, right=.972, top=.81, bottom=.13, wspace=.33, hspace=.47)
    a, b, c, d, e, f = axes.ravel()
    draw_cloud(a, single, f'单帧回波 · {len(single)} 点')
    draw_cloud(b, window, f'0.6 s 叠加 · {len(window)} 点')
    rows = [('go2_static', 'Go2 静止', '#72889D'), ('go2_moving', 'Go2 行进', ROBOTS[1]),
            ('simulation_exploration', '仿真探索', ROBOTS[0])]
    for key, label, color in rows:
        if key in groups:
            sectors = groups[key][1]
            frequency = np.bincount(sectors, minlength=73) / len(sectors) * 100
            c.step(np.arange(len(frequency)), frequency, where='mid', color=color, label=label, lw=1.7)
    greatest = max(groups[key][1].max() for key, _, _ in rows if key in groups)
    c.set(xlim=(0, greatest + 1), ylim=(0, None))
    c.legend(fontsize=9)
    trend_axes(c, '逐帧方位分布', '有回波的 5° 扇区数', '帧比例 / %')
    geometry(d, lab)
    for robot, color in enumerate(ROBOTS, 1):
        xy = np.array([(float(r['x_m']), float(r['y_m'])) for r in trace if int(r['robot']) == robot])
        d.plot(*xy.T, lw=1.35, color=color, label=f'R{robot}')
        d.scatter(*xy[0], s=26, color=color, edgecolor='white', zorder=4)
    d.legend(loc='upper right', ncol=2, fontsize=8)
    d.set_title('房间布置与双机轨迹', loc='left')
    with np.load(folder / 'maps.npz') as maps:
        show_grid(e, lab, maps['fused_final'])
    e.set_title('15 cm 在线融合图', loc='left')
    grid = fine_map(out / '01_occupancy_03cm.npz', folder, trace, lab, cell)
    f.imshow(grid, origin='lower', interpolation='none', cmap=OCCUPANCY, norm=NORM,
             extent=(0, lab.width*lab.resolution, 0, lab.height*lab.resolution))
    f.set(xticks=[0, 4, 8], yticks=[0, 3, 6])
    f.set_title('3 cm 离线重投影', loc='left')
    map_legend(fig)
    save_figure(out, fig, '01_sparse_exploration', '增强纸箱迷宫的双机探索',
                f'种子 {row["seed"]} · R1 单帧 t = {time:.2f} s · 窗口在 {end:.1f} s 结束，含 {frames} 帧。',
                '二维仿真  /  点云与方位统计使用 0.20–2.40 m 水平范围和同一高度切片。')
    return dict(robot=1, source_frame_time_s=time, window_end_s=end, source_frames=frames,
                single_frame_points=len(single), window_points=len(window), fine_grid_cell_m=cell)


def plot_slam(root, row, trials, out):
    folder = root / 'runs' / row['run']
    fig, axes = plt.subplots(2, 3, figsize=(14.5, 9.7))
    fig.subplots_adjust(left=.075, right=.972, top=.81, bottom=.13, wspace=.36, hspace=.50)
    a, b, c, d, e, f = axes.ravel()
    with np.load(folder / 'estimates.npz') as tracks:
        pairs = tracks['accepted_pairs']
        first, second = tracks['r1'], tracks['r2']
        for j, (i1, i2) in enumerate(pairs):
            a.plot([first[i1, 0], second[i2, 0]], [first[i1, 1], second[i2, 1]],
                   color='#697188', lw=.9, alpha=.55, label='接收回环' if not j else None)
        for i, (track, color) in enumerate(zip((first, second), ROBOTS, strict=True), 1):
            a.plot(*track[:, :2].T, color=color, lw=1.5, label=f'R{i}')
    a.set_aspect('equal')
    a.legend(ncol=3, fontsize=8, loc='upper right', handlelength=1.2)
    trend_axes(a, '优化后双机轨迹与接收回环', 'x / m', 'y / m')
    with np.load(folder / 'maps.npz') as maps:
        cell = float(maps['cell_m'])
        ox, oy = maps['origin_xy']
        h, w = maps['reference'].shape
        extent = ox, ox+w*cell, oy, oy+h*cell
        for ax, key, title in ((b, 'reference', '房间占据真值'), (c, 'merged', '15 cm 双机合图')):
            ax.imshow(maps[key], extent=extent, origin='lower', cmap=OCCUPANCY, norm=NORM, interpolation='none')
            ax.set(xlim=(-2., 8.), ylim=(-11., 2.5), xlabel='x / m', ylabel='y / m')
            ax.set_title(title, loc='left')
    matches = [r for r in read_rows(folder / 'matches.csv') if r['forward_pass'] == 'True'
               and r['reverse_pass'] == 'True']
    d.scatter([int(r['robot_1_frame']) for r in matches], [int(r['robot_2_frame']) for r in matches],
              s=9, color='#A5B1BD', alpha=.64, label='双向匹配通过')
    d.scatter(*pairs.T, color=ROBOTS[0], s=30, label='共识接收')
    d.legend(fontsize=8, loc='upper left')
    trend_axes(d, '展示样例的回环帧对', 'R1 窗口编号', 'R2 窗口编号')
    mode_labels = ('单回环', '多帧共识')
    for mode, offset, color, label in zip(('single', 'vote'), (-.17, .17), ROBOTS, mode_labels, strict=True):
        counts = [sum(r['false_edges'] for r in trials if r['scene'] == scene and r['mode'] == mode)
                  for scene in ('revisit', 'alias')]
        bars = e.bar(np.arange(2) + offset, counts, width=.32, color=color, label=label)
        e.bar_label(bars, padding=2, fontsize=9)
    e.set(xticks=[0, 1], xticklabels=('共同重访', '相似通道'), ylim=(0, 6.2))
    e.legend(fontsize=8, loc='upper left')
    trend_axes(e, '各组误接收回环累计', '', '错误回环 / 条')
    for seed in sorted({r['seed'] for r in trials}):
        pair = [next(r['r2_final_ate_m'] for r in trials
                     if r['seed'] == seed and r['scene'] == 'revisit' and r['mode'] == mode)
                for mode in ('single', 'vote')]
        f.plot([0, 1], pair, marker='o', ms=4, lw=1.1, color='#74899C', alpha=.80)
    f.set(xticks=[0, 1], xticklabels=mode_labels, xlim=(-.28, 1.28))
    trend_axes(f, '共同重访的 R2 轨迹误差', '', '绝对轨迹误差 / m')
    map_legend(fig)
    save_figure(out, fig, '03_sparse_distributed_slam', '分布式 SLAM 与邻域回环共识',
                f'共同重访 · 种子 {row["seed"]} · {row["correct_edges"]} 条正确回环 · '
                f'R2 轨迹误差 {row["r2_final_ate_m"]:.2f} m。',
                '二维仿真  /  两机沿各自预设路径采集  /  右下两图汇总各组全部五个种子。')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('exploration', 'slam', 'out'):
        parser.add_argument(key, type=Path)
    parser.add_argument('--field', type=Path, help='Go2 data_validation real_lidar_extract.npz')
    parser.add_argument('--font', type=Path)
    args = parser.parse_args()
    args.out.mkdir(exist_ok=False)
    style(args.font)
    exploration, slam = data(args.exploration), data(args.slam)
    groups = profiles(args.exploration, args.slam, args.field, args.out)
    selected = []
    cloud = None
    for label, row in examples(exploration, slam):
        if 'run' in row:
            plot_slam(args.slam, row, slam, args.out)
        elif row['network'] == 'outage':
            plot_exploration(args.exploration, row, label, '02_sparse_exploration_outage', args.out)
        else:
            cloud = plot_cloud_and_maps(args.exploration, row, groups, args.out)
        selected.append(dict(case=label, run=row.get('run_id', row.get('run')), seed=row['seed'],
                             t90_s=row.get('time_to_90_s'), final_coverage=row.get('final_coverage'),
                             occupied_iou=row.get('final_occupied_iou', row.get('map_occupied_iou')),
                             lidar_offline_scans=row['lidar_offline_scans'],
                             r2_ate_m=row.get('r2_final_ate_m'), correct_edges=row.get('correct_edges'),
                             false_edges=row.get('false_edges')))
    if not selected:
        raise ValueError('No trial met the display criteria')
    write_csv(args.out / 'selected_trials.csv', selected)
    write_json(args.out / 'selection.json', dict(
        exploration_total=len(exploration), slam_total=len(slam), selected=selected, cloud_example=cloud,
        selection_rule='gait_showcase.examples: require t90, two moving robots and lidar dropout for both exploration '
        'conditions; rank by IoU, coverage, time and seed. Require true loop(s), zero false loops and lidar dropout '
        'for revisit vote; rank by R2 ATE, IoU and seed.'))


if __name__ == '__main__':
    main()
