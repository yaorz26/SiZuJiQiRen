"""Render report figures from saved lab experiment data."""

import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager as fonts
from matplotlib.colors import BoundaryNorm, ListedColormap
from matplotlib.lines import Line2D
from matplotlib.patches import Polygon, Rectangle
import numpy as np

from .model import Lab
from .room import RoomLab


INK = '#172B40'
MUTED = '#465C70'
LIGHT = '#E1E8EE'
ROBOTS = ('#007D84', '#CE602E')
STRATEGY = {'single': ('单机', '#577287'), 'fixed': ('双机固定分区', '#3861A4'),
            'auction': ('双机动态分配', '#B64E26')}
OCCUPANCY = ListedColormap(['#C9D3DE', '#FDFDF9', '#263C52'])
NORM = BoundaryNorm([-1.5, -.5, 50, 101], OCCUPANCY.N)
ROOM_SURFACES = {'wall': '#637788', 'partition': '#637788', 'cabinet': '#718F9D', 'table_leg': '#56615C',
                 'loose_carton': '#BE9259', 'carton': '#BE9259', 'moving_cart': '#B6533B', 'robot': ROBOTS[1]}


def style(font_path):
    candidates = ['Microsoft YaHei', 'Noto Sans CJK SC', 'Source Han Sans SC', 'SimHei']
    if font_path:
        fonts.fontManager.addfont(font_path)
        candidates.insert(0, fonts.FontProperties(fname=font_path).get_name())
    plt.rcParams.update({'font.family': 'sans-serif', 'font.sans-serif': candidates + ['DejaVu Sans'],
                         'axes.unicode_minus': False, 'figure.facecolor': '#FFFFFF',
                         'savefig.facecolor': '#FFFFFF', 'font.size': 11, 'text.color': INK,
                         'axes.labelcolor': INK, 'axes.edgecolor': '#A8B7C5',
                         'xtick.color': MUTED, 'ytick.color': MUTED, 'axes.titlesize': 12,
                         'axes.titleweight': 'bold', 'legend.frameon': False, 'svg.fonttype': 'path'})


class Figures:
    def __init__(self, root, out):
        self.root = root
        self.out = out
        self.protocol = json.loads((root / 'protocol.json').read_text(encoding='utf-8'))
        self.result = json.loads((root / 'results.json').read_text(encoding='utf-8'))
        room = self.protocol.get('room')
        self.labs = {scene: RoomLab(self.protocol, scene, room) if room else Lab(self.protocol, scene)
                     for scene in self.protocol['scenes']}
        self.seed = self.protocol['seeds'][0] if len(self.result['trials']) > 7 else 7

    def trial(self, scene, strategy='auction', network='nominal'):
        return self.root / 'runs' / f'{scene}__{strategy}__s{self.seed:02d}__{network}'

    def save(self, fig, name, title, note, footer='双机结项实验  /  二维仿真数据'):
        save_figure(self.out, fig, name, title, note, footer)

    def layout(self):
        fig, axes = plt.subplots(1, 2, figsize=(12.6, 6.0))
        fig.subplots_adjust(left=.082, right=.965, bottom=.145, top=.79, wspace=.25)
        for ax, lab in zip(axes, self.labs.values(), strict=True):
            geometry(ax, lab)
            for i, ((x, y), angle) in enumerate(zip(lab.starts, lab.scene['frame_quarter_turns'], strict=True)):
                px, py = (x + .5) * lab.resolution, (y + .5) * lab.resolution
                ax.scatter(px, py, s=92, c=ROBOTS[i], edgecolors='white', linewidths=1.3, zorder=4)
                ax.annotate(f'R{i+1}', (px, py), xytext=(0, -18), textcoords='offset points',
                            ha='center', color=ROBOTS[i], fontweight='bold')
                theta = angle * np.pi / 2
                ax.arrow(px, py, .46 * np.cos(theta), .46 * np.sin(theta), color=ROBOTS[i],
                         width=.02, head_width=.14, length_includes_head=True, zorder=3)
            cartons = len(lab.cartons)
            if isinstance(lab, RoomLab):
                cartons = sum(surface.name in ('carton', 'loose_carton') for surface in lab.surfaces)
            ax.set_title(f'{lab.scene["title"]}  ·  {cartons} 个纸箱', loc='left', pad=10)
        note = ('虚拟房间 9.60 × 7.20 m，含纸箱、隔墙和家具。R1、R2 为起点，箭头表示初始朝向。'
                if self.protocol.get('room') else
                '虚拟房间 9.60 × 7.20 m，纸箱平面尺寸 0.45 × 0.45 m。R1、R2 为起点，箭头表示初始朝向。')
        self.save(fig, '01_carton_maze_layout', '实验室纸箱迷宫布置', note)

    def lidar(self):
        lab = self.labs['branches']
        fig, axes = plt.subplots(1, 2, figsize=(12.6, 6.0))
        fig.subplots_adjust(left=.082, right=.965, bottom=.145, top=.80, wspace=.25)
        with np.load(self.trial('branches') / 'lidar.npz') as data:
            for robot, ax in enumerate(axes, 1):
                matching = np.flatnonzero((data['robot'] == robot) & np.isclose(data['time_s'], 12.0))
                sample = matching[0]
                origin = np.array([data['x_m'][sample], data['y_m'][sample]])
                theta = data['angle_rad'] + data['yaw_rad'][sample]
                endpoints = origin + data['range_m'][sample, :, None] * np.stack((np.cos(theta), np.sin(theta)), axis=1)
                hits = data['hit'][sample]
                geometry(ax, lab)
                show = np.flatnonzero(hits)[::4]
                for x, y in endpoints[show]:
                    ax.plot([origin[0], x], [origin[1], y], color=ROBOTS[robot-1], lw=.65, alpha=.35)
                ax.scatter(*endpoints[hits].T, s=12, c=ROBOTS[robot-1], zorder=3, edgecolors='none')
                ax.scatter(*origin, s=75, marker='o', c=ROBOTS[robot-1], edgecolors='white', zorder=4)
                ax.set_title(f'R{robot}  ·  {hits.sum()} 个回波端点', loc='left', pad=10)
        self.save(fig, '02_simulated_lidar', '双机二维雷达回波',
                  f'分岔通道 · 动态分配 · 种子 {self.seed} · t = 12.0 s。散点为合成回波，连线抽样显示测距方向。')

    def trajectories(self):
        fig, axes = plt.subplots(1, 2, figsize=(12.6, 6.0))
        fig.subplots_adjust(left=.081, right=.963, bottom=.145, top=.79, wspace=.25)
        for (scene, lab), ax in zip(self.labs.items(), axes, strict=True):
            geometry(ax, lab)
            folder = self.trial(scene)
            data = read_rows(folder / 'trajectory.csv')
            metrics = json.loads((folder / 'metrics.json').read_text(encoding='utf-8'))
            for i, color in enumerate(ROBOTS, 1):
                xy = np.array([(float(row['x_m']), float(row['y_m'])) for row in data if int(row['robot']) == i])
                ax.plot(*xy.T, color=color, lw=1.8, alpha=.82,
                        label=f'R{i}  {metrics[f"robot_{i}_distance_m"]:.1f} m', zorder=2)
                ax.scatter(*xy[0], s=62, marker='o', color=color, edgecolors='white', zorder=4)
                ax.scatter(*xy[-1], s=62, marker='D', color=color, edgecolors='white', zorder=4)
            ax.set_title(lab.scene['title'], loc='left', pad=10)
            ax.legend(loc='upper right', fontsize=9, bbox_to_anchor=(1, 1.015), ncol=2,
                      columnspacing=.8, handlelength=1.2)
        self.save(fig, '03_dual_robot_trajectories', '双机协同探索轨迹',
                  f'动态分配 · 种子 {self.seed} · 固定观测窗口 108 s。圆点为起点，菱形为终点。')

    def maps(self):
        fig, axes = plt.subplots(2, 4, figsize=(13.7, 7.5))
        fig.subplots_adjust(left=.092, right=.975, bottom=.16, top=.80, hspace=.38, wspace=.22)
        for (scene, lab), row in zip(self.labs.items(), axes, strict=True):
            with np.load(self.trial(scene) / 'maps.npz') as maps:
                truth = np.where(maps['truth_occupied'], 100, 0)
                grids = [truth, *maps['local_world'], maps['fused_final']]
            for i, (ax, grid) in enumerate(zip(row, grids, strict=True)):
                show_grid(ax, lab, grid)
                ax.set_title(('场景真值', 'R1 局部地图', 'R2 局部地图', '融合地图')[i], loc='left', pad=7)
            row[0].text(-.17, .50, lab.scene['title'], transform=row[0].transAxes,
                        rotation=90, ha='center', va='center', fontweight='bold')
        map_legend(fig)
        self.save(fig, '04_local_and_fused_maps', '局部地图与融合地图',
                  f'动态分配 · 种子 {self.seed}。局部地图已转换到实验室坐标，可直接比较覆盖范围。')

    def evolution(self):
        scene = 'branches'
        lab = self.labs[scene]
        folder = self.trial(scene)
        fig, axes = plt.subplots(1, 4, figsize=(13.2, 4.55))
        fig.subplots_adjust(left=.06, right=.975, bottom=.23, top=.74, wspace=.27)
        series = {float(r['time_s']): float(r['coverage']) for r in read_rows(folder / 'timeseries.csv')}
        with np.load(folder / 'maps.npz') as maps:
            for ax, time, grid in zip(axes, maps['snapshot_s'], maps['fused_snapshots'], strict=True):
                show_grid(ax, lab, grid)
                ax.set_title(f'{time:g} s  ·  {series[time]:.0%}', loc='left', pad=7)
        map_legend(fig)
        self.save(fig, '05_map_evolution', '融合地图随探索进度更新',
                  f'分岔通道 · 动态分配 · 种子 {self.seed}。百分比为真值空闲区域的观测覆盖率。')

    def rows(self, scene, strategy, network='nominal'):
        return [row for row in self.result['trials'] if (row['scene'], row['strategy'], row['network'])
                == (scene, strategy, network)]

    def series(self, rows):
        time_series = [read_rows(self.root / 'runs' / row['run_id'] / 'timeseries.csv') for row in rows]
        time = np.array([float(row['time_s']) for row in time_series[0]])
        coverage = np.array([[float(row['coverage']) for row in trial] for trial in time_series])
        return time, coverage * 100

    def coverage(self):
        fig, axes = plt.subplots(1, 2, figsize=(12.6, 5.6), sharey=True)
        fig.subplots_adjust(left=.091, right=.965, top=.76, bottom=.17, wspace=.19)
        for (scene, lab), ax in zip(self.labs.items(), axes, strict=True):
            for strategy, (label, color) in STRATEGY.items():
                band(ax, *self.series(self.rows(scene, strategy)), label, color)
            ax.axhline(90, color=MUTED, lw=.8, ls='--')
            trend_axes(ax, lab.scene['title'], '探索时间 / s', '观测覆盖率 / %')
            ax.set_ylim(0, 103)
            ax.set_xlim(0, 108)
        handles, labels = axes[0].get_legend_handles_labels()
        fig.legend(handles, labels, loc='upper right', bbox_to_anchor=(.967, .873), ncol=3, fontsize=10)
        self.save(fig, '06_coverage_over_time', '三种策略的覆盖率曲线',
                  '每种策略每种布置 5 次。实线为中位数，阴影为四分位区间，虚线标出 90% 的覆盖目标。')

    def comparison(self):
        metrics = [('time_to_90_s', '达到 90% 覆盖 / s', 1),
                   ('final_coverage', '最终观测覆盖率 / %', 100),
                   ('final_occupied_iou', '最终障碍栅格 IoU / %', 100),
                   ('distance_m', '累计行进距离 / m', 1)]
        fig, axes = plt.subplots(2, 2, figsize=(12.6, 7.2))
        fig.subplots_adjust(left=.105, right=.969, top=.75, bottom=.10, hspace=.62, wspace=.32)
        for (metric, title, scale), ax in zip(metrics, axes.ravel(), strict=True):
            for center, scene in enumerate(self.labs):
                for offset, (strategy, (_, color)) in zip((-.23, 0, .23), STRATEGY.items(), strict=True):
                    trials = self.rows(scene, strategy)
                    values = [r[metric] * scale for r in trials if r[metric] is not None]
                    if values:
                        yy = center + offset
                        ax.scatter(values, yy + np.linspace(-.06, .06, len(values)), c=color, s=24, alpha=.65)
                        ax.scatter(np.median(values), yy, c=color, s=52, marker='|', linewidths=2.2, zorder=3)
                    if len(values) < len(trials):
                        ax.text(.99, (center + offset + .5) / 2, f'{len(trials)-len(values)} 次未达',
                                transform=ax.transAxes, ha='right', va='center', color=color, fontsize=8)
            ax.set_yticks(range(len(self.labs)), [lab.scene['title'] for lab in self.labs.values()])
            ax.set_ylim(-.48, len(self.labs) - .52)
            ax.set_title(title, loc='left', pad=8)
            ax.grid(axis='x', color=LIGHT, linewidth=.7)
            ax.set_axisbelow(True)
            ax.spines[['right', 'top']].set_visible(False)
        handles = [Line2D([], [], color=color, marker='o', linestyle='None', label=label)
                   for label, color in STRATEGY.values()]
        fig.legend(handles=handles, loc='upper right', bbox_to_anchor=(.967, .866), ncol=3, fontsize=10)
        self.save(fig, '07_strategy_comparison', '对照实验逐次结果',
                  '圆点表示单次运行，短竖线表示中位数。累计距离为同次运行中参与机器人的距离之和。')

    def outage(self):
        outage = self.protocol['outage']
        scene = outage['scene']
        start, stop = (outage[key] * self.protocol['tick_s'] for key in ('start_tick', 'end_tick'))
        fig, axes = plt.subplots(1, 2, figsize=(12.6, 5.55), gridspec_kw={'width_ratios': [1.45, 1]})
        fig.subplots_adjust(left=.084, right=.963, top=.80, bottom=.17, wspace=.29)
        left, right = axes
        for network, label, color in [('nominal', '正常通信', '#3662A2'), ('outage', '注入断链', '#BC562C')]:
            band(left, *self.series(self.rows(scene, 'auction', network)), label, color)
        left.axvspan(start, stop, color='#E1A579', alpha=.22, label='R2 断链窗口')
        left.axhline(90, color=MUTED, lw=.8, ls='--')
        left.set_xlim(0, self.protocol['tick_s'] * self.protocol['duration_ticks'] if self.protocol.get('room') else 68)
        left.set_ylim(0, 104)
        trend_axes(left, '服务器收到的地图', '探索时间 / s', '观测覆盖率 / %')
        left.legend(loc='lower right', fontsize=9)
        for pair in self.result['paired']:
            if pair['network'] != 'outage' or not pair['both_reached_90']:
                continue
            seed = pair['seed']
            nominal = next(row for row in self.rows(scene, 'auction') if row['seed'] == seed)
            affected = nominal['time_to_90_s'] + pair['delta_t90_s']
            right.plot([0, 1], [nominal['time_to_90_s'], affected], 'o-', lw=1.2, ms=5,
                       color='#A35F3A', alpha=.6)
        right.set_xlim(-.28, 1.28)
        right.set_xticks([0, 1], ['正常通信', '注入断链'])
        trend_axes(right, '配对的覆盖目标耗时', '', '达到 90% / s')
        self.save(fig, '08_link_outage', '短时通信中断对协同探索的影响',
                  f'分岔通道 · 动态分配 · 5 组配对。t = {start:g}–{stop:g} s 暂停 R2 地图上报。')

    def historical_cloud(self, cloud_path):
        stamp = json.loads(cloud_path.with_suffix('.json').read_text(encoding='utf-8'))
        with np.load(cloud_path) as array:
            x, y, z = array['xyz_m'].T
        fig, axes = plt.subplots(1, 2, figsize=(12.6, 5.8), gridspec_kw={'width_ratios': [1.12, 1]})
        fig.subplots_adjust(left=.083, right=.91, top=.79, bottom=.15, wspace=.31)
        colors = dict(c=z, cmap='viridis', vmin=-.2, vmax=1.0, s=7, alpha=.76, linewidths=0)
        axes[0].scatter(x, y, **colors)
        axes[0].scatter(0, 0, marker='+', s=85, c=INK, zorder=4)
        axes[0].set_aspect('equal', adjustable='box')
        render = axes[1].scatter(x, z, **colors)
        trend_axes(axes[0], '俯视投影', '机身 x / m', '机身 y / m')
        trend_axes(axes[1], '高度剖面', '机身 x / m', '机身 z / m')
        axes[1].set_ylim(-.24, 1.05)
        bar = fig.colorbar(render, ax=axes[1], fraction=.056, pad=.045)
        bar.set_label('机身 z / m')
        self.save(fig, '09_historical_go2_pointcloud', 'Go2 双箱场景点云',
                  f'{stamp["frame_id"]} 坐标。{stamp["frames"]} 帧内筛选得到 {stamp["selected_points"]:,} 个点，颜色表示机身高度坐标。',
                  '历史单机实测  /  2026-11-18 双箱静止录制  /  录制内 10.0–10.6 s')

    def historical_trajectory(self, csv_path):
        data = read_rows(csv_path)
        times = np.array([float(row['record_elapsed_s']) for row in data])
        points = np.array([(float(row['x_m']), float(row['y_m'])) for row in data])
        points -= points[0]
        displacements = np.linalg.norm(points, axis=1)
        fig, (left, right) = plt.subplots(1, 2, figsize=(12.6, 5.8))
        fig.subplots_adjust(left=.084, right=.964, top=.79, bottom=.15, wspace=.30)
        left.plot(*points.T, color=ROBOTS[0], linewidth=1.4)
        left.scatter(*points[0], s=50, marker='o', color=ROBOTS[0], label='起点')
        left.scatter(*points[-1], s=45, marker='D', color=ROBOTS[1], label='终点')
        left.legend(fontsize=9)
        left.set_aspect('equal', adjustable='datalim')
        right.plot(times, displacements, color=ROBOTS[0], lw=1.6)
        trend_axes(left, '原厂里程计轨迹', '相对起点 x / m', '相对起点 y / m')
        trend_axes(right, '离起点的平面距离', '记录时间 / s', '里程计位移 / m')
        self.save(fig, '10_historical_go2_trajectory', 'Go2 单机往返记录',
                  f'原厂里程计共 {len(points):,} 个采样。坐标已平移至首帧，数值表示里程计估计。',
                  '历史单机实测  /  2026-11-18  outback_slam_01_165956_20897')


def read_rows(path):
    with path.open(encoding='utf-8-sig', newline='') as stream:
        return list(csv.DictReader(stream))


def save_figure(out, fig, name, title, note, footer):
    fig.text(.045, .958, title, va='top', fontsize=20, fontweight='bold')
    fig.text(.046, .901, note, va='top', color=MUTED, fontsize=10)
    fig.text(.046, .022, footer, color=MUTED, fontsize=9)
    fig.savefig(out / f'{name}.png', dpi=185)
    fig.savefig(out / f'{name}.svg')
    plt.close(fig)


def geometry(ax, lab):
    if isinstance(lab, RoomLab):
        return room_geometry(ax, lab)
    r = lab.resolution
    ax.add_patch(Rectangle((0, 0), lab.width * r, lab.height * r, facecolor='#F8F7F2', edgecolor=INK, lw=1.4))
    for x, y, size in lab.cartons:
        ax.add_patch(Rectangle((x * r, y * r), size * r, size * r,
                               facecolor='#CFAB7B', edgecolor='#8B633C', lw=.7))
    ax.set_xlim(0, lab.width * r)
    ax.set_ylim(0, lab.height * r)
    ax.set_aspect('equal')
    ax.set_xticks([0, 2, 4, 6, 8])
    ax.set_yticks([0, 2, 4, 6])
    ax.set_xlabel('实验室 x / m')
    ax.set_ylabel('实验室 y / m')
    ax.grid(color='#8D9CA9', linewidth=.4, alpha=.34)
    ax.set_axisbelow(True)


def room_geometry(ax, lab, moving=()):
    for obj in [*lab.surfaces, *moving]:
        corners = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]]) * np.array(obj.size) / 2
        c, s = np.cos(obj.yaw), np.sin(obj.yaw)
        corners = corners @ np.array([[c, s], [-s, c]]) + obj.center
        ax.add_patch(Polygon(corners, facecolor=ROOM_SURFACES[obj.name], edgecolor='white', linewidth=.35, alpha=.88))
    ax.set(xlim=(0, lab.width*lab.resolution), ylim=(0, lab.height*lab.resolution), aspect='equal',
           xlabel='实验室 x / m', ylabel='实验室 y / m')
    ax.grid(color=LIGHT, linewidth=.55)
    ax.set_axisbelow(True)


def show_grid(ax, lab, grid):
    ax.imshow(grid, origin='lower', interpolation='none', cmap=OCCUPANCY, norm=NORM,
              extent=(0, lab.width * lab.resolution, 0, lab.height * lab.resolution))
    ax.set_xticks([0, 4, 8])
    ax.set_yticks([0, 3, 6])
    ax.tick_params(labelsize=9)


def map_legend(fig):
    swatches = [Rectangle((0, 0), 1, 1, facecolor=color, edgecolor='#94A3B2') for color in OCCUPANCY.colors]
    fig.legend(swatches, ['未知', '空闲', '占据'], title='栅格状态  /  坐标单位 m', loc='lower right',
               bbox_to_anchor=(.974, .025), ncol=3, fontsize=9, columnspacing=1.4)


def trend_axes(ax, title, x, y):
    ax.set_title(title, loc='left', pad=8)
    ax.set_xlabel(x)
    ax.set_ylabel(y)
    ax.grid(color=LIGHT, linewidth=.8)
    ax.set_axisbelow(True)
    ax.spines[['right', 'top']].set_visible(False)


def band(ax, time, observations, label, color):
    lo, median, hi = np.quantile(observations, [.25, .5, .75], axis=0)
    ax.fill_between(time, lo, hi, color=color, alpha=.17, lw=0, step='post')
    ax.step(time, median, where='post', color=color, lw=2.0, label=label)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--out', type=Path)
    parser.add_argument('--field-cloud', type=Path)
    parser.add_argument('--field-trajectory', type=Path)
    parser.add_argument('--font', type=Path, help='Optional path to a CJK font')
    args = parser.parse_args()
    out = args.out or args.run / 'figures'
    out.mkdir(exist_ok=False)
    style(args.font)
    figures = Figures(args.run, out)
    for make in (figures.layout, figures.lidar, figures.trajectories, figures.maps, figures.evolution,
                 figures.coverage, figures.comparison, figures.outage):
        make()
    if args.field_cloud:
        figures.historical_cloud(args.field_cloud)
    if args.field_trajectory:
        figures.historical_trajectory(args.field_trajectory)
    print(out)


if __name__ == '__main__':
    main()
