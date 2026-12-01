"""Draw the reported distributed SLAM and loop verification figures from archived values."""

import argparse
import json
from pathlib import Path

from matplotlib.patches import Rectangle
import numpy as np

from ..lab_sim.model import Lab, read_protocol
from ..lab_sim.room import RoomLab
from ..lab_sim.plots import (Figures, LIGHT, MUTED, NORM, OCCUPANCY, ROBOTS, map_legend, plt, room_geometry,
                             read_rows, style, trend_axes)
from .se2 import compose, transform


VOTE = '#007D84'
SINGLE = '#B96136'
MODES = ('single', 'vote', 'outage')
MODE_LABELS = ('单侧单回环', '双端多帧共识', '共识 + 断链')


class SlamFigures(Figures):
    def __init__(self, root, out):
        self.root = root
        self.out = out
        self.result = json.loads((root / 'results.json').read_text(encoding='utf-8'))
        self.room = json.loads((root / 'protocol.json').read_text(encoding='utf-8')).get('room')
        self.seed = json.loads((root / 'manifest.json').read_text(encoding='utf-8'))['seeds'][0]

    def trial(self, scene, mode=None):
        parent = self.root / 'runs' / f'{scene}__s{self.seed:02d}'
        return parent / mode if mode else parent

    def subset(self, scene, mode):
        return [row for row in self.result['trials'] if row['scene'] == scene and row['mode'] == mode]

    def trajectories(self):
        fig, axes = plt.subplots(1, 3, figsize=(13.9, 5.35))
        fig.subplots_adjust(left=.067, right=.973, top=.77, bottom=.18, wspace=.27)
        with (np.load(self.trial('revisit') / 'observations.npz') as obs,
              np.load(self.trial('revisit', 'vote') / 'estimates.npz') as estimates):
            reference = [estimates[f'r{i}_reference'] for i in (1, 2)]
            tracks = [[compose(reference[i-1][0], obs[f'r{i}_{stage}']) for i in (1, 2)]
                      for stage in ('odometry', 'local')]
            tracks.append([estimates['r1'], estimates['r2']])
            envelope = np.concatenate([*reference, *(path for stage in tracks for path in stage)])[:, :2]
            x_limits, y_limits = np.vstack((envelope.min(axis=0) - .65, envelope.max(axis=0) + .65)).T
            for ax, paths, title in zip(axes, tracks, ('漂移里程计', '各机局部扫描匹配', '节点共识与位姿图优化'), strict=True):
                for i, (path, truth) in enumerate(zip(paths, reference, strict=True)):
                    ax.plot(*truth[:, :2].T, '--', c='#8B9AA6', alpha=.85, lw=1.1)
                    ax.plot(*path[:, :2].T, c=ROBOTS[i], lw=1.8, label=f'R{i+1}')
                    ax.scatter(*path[0, :2], c=ROBOTS[i], s=23, zorder=4, edgecolors='white')
                ax.set_aspect('equal')
                ax.set(xlim=x_limits, ylim=y_limits)
                trend_axes(ax, title, 'R1 坐标 x / m', 'R1 坐标 y / m')
            axes[-1].plot([], [], '--', c='#8B9AA6', label='仿真真值')
        fig.legend(*axes[-1].get_legend_handles_labels(), loc='upper right', bbox_to_anchor=(.97, .906), ncol=3)
        self.save(fig, '12_slam_trajectories', '双机分布式 SLAM 轨迹',
                  f'共同重访 · 种子 {self.seed}。前两栏用真实起点放置局部轨迹。第三栏的对齐来自回环。')

    def loop_evidence(self):
        fig, axes = plt.subplots(2, 2, figsize=(12.9, 8.1))
        fig.subplots_adjust(left=.088, right=.974, bottom=.098, top=.79, wspace=.30, hspace=.43)
        config = read_protocol()
        lab = RoomLab(config, 'branches', self.room) if self.room else Lab(config, 'branches')
        examples = [('revisit', 'vote', '共同重访 · 接受的正确候选'),
                    ('alias', 'single', '相似通道 · 单侧基线接受的误配')]
        for (scene, mode, title), (left, right) in zip(examples, axes, strict=True):
            rows = read_rows(self.trial(scene, mode) / 'matches.csv')
            correct = scene == 'revisit'
            selected = [row for row in rows if row['chosen'] == 'True'
                        and (row['correct_under_truth'] == 'True') == correct]
            if not selected:
                left.set_axis_off()
                right.set_axis_off()
                left.text(.5, .5, '本轮没有该类型的已接收候选', ha='center', transform=left.transAxes)
                continue
            pair = max(selected, key=lambda row: float(row['forward_score']))
            if self.room:
                room_geometry(left, lab)
            else:
                for x, y, width in lab.cartons:
                    cell = lab.resolution
                    left.add_patch(Rectangle((x*cell, y*cell), width*cell, width*cell,
                                             facecolor='#D3B38B', edgecolor='#A77F55', lw=.45, alpha=.65))
            with np.load(self.trial(scene) / 'observations.npz') as data:
                indices = [int(pair[f'robot_{i}_frame']) for i in (1, 2)]
                for i, index in enumerate(indices, 1):
                    path = data[f'r{i}_truth']
                    left.plot(*path[:, :2].T, lw=1.65, color=ROBOTS[i-1], label=f'R{i}')
                    left.scatter(*path[index, :2], s=70, edgecolors='white', color=ROBOTS[i-1], zorder=i+2)
                    angle = data['angles_rad']
                    keep = data[f'r{i}_returns'][index]
                    ranges = data[f'r{i}_ranges'][index, keep]
                    points = np.column_stack((np.cos(angle[keep]), np.sin(angle[keep]))) * ranges[:, None]
                    if i == 2:
                        pose = np.array([float(pair[key]) for key in ('rel_x_m', 'rel_y_m', 'rel_yaw_rad')])
                        points = transform(pose, points)
                    right.scatter(*points.T, s=12, color=ROBOTS[i-1], alpha=.68, label=f'R{i}', linewidths=0)
            trend_axes(left, title, '实验室 x / m', '实验室 y / m')
            left.set(xlim=(0, 9.6), ylim=(0, 7.2), aspect='equal')
            distance = float(pair['ground_distance_m'])
            left.text(.03, .03, f'候选点真实相距 {distance:.2f} m', transform=left.transAxes, fontsize=9,
                      bbox=dict(facecolor='white', edgecolor=LIGHT, alpha=.96))
            trend_axes(right, f'配准回波 · 重叠率 {float(pair["forward_overlap"]):.0%}', '关键帧 x / m', '关键帧 y / m')
            right.set_aspect('equal', adjustable='box')
        fig.legend(*axes[0, 1].get_legend_handles_labels(), loc='upper right', bbox_to_anchor=(.97, .86), ncol=2)
        self.save(fig, '13_loop_match_evidence', '回环的几何证据与相似通道误配',
                  f'种子 {self.seed}。左列为测试参考位置，右列为算法配准后的雷达回波。')

    def maps(self):
        fig, axes = plt.subplots(2, 3, figsize=(13.7, 8.35))
        fig.subplots_adjust(left=.081, right=.982, bottom=.13, top=.80, wspace=.20, hspace=.31)
        for scene, row in zip(('revisit', 'alias'), axes, strict=True):
            with (np.load(self.trial(scene, 'single') / 'maps.npz') as single,
                  np.load(self.trial(scene, 'vote') / 'maps.npz') as vote):
                cell = vote['cell_m']
                ox, oy = vote['origin_xy']
                w, h = vote['reference'].shape[1], vote['reference'].shape[0]
                extent = (ox, ox+w*cell, oy, oy+h*cell)
                grids = [vote['reference'], single['merged'], vote['merged'] if 'merged' in vote else None]
                for ax, matrix, title in zip(row, grids, ('场景真值', '单侧单回环', '双端多帧共识'), strict=True):
                    ax.set_title(title, loc='left', pad=8)
                    if matrix is None:
                        ax.set_facecolor('#F5F8FB')
                        ax.text(.50, .56, '拒绝对齐', transform=ax.transAxes, ha='center', fontsize=15, weight='bold')
                        ax.text(.50, .40, '两机各自保留局部地图', transform=ax.transAxes, ha='center', color=MUTED)
                        ax.set_xticks([])
                        ax.set_yticks([])
                    else:
                        ax.imshow(matrix, extent=extent, origin='lower', cmap=OCCUPANCY, norm=NORM, interpolation='none')
                        if scene == 'revisit':
                            ax.set(xlim=(-1.8, 7.4), ylim=(-9.9, 1.9))
                        else:
                            ax.set(xlim=(-3, 6.6), ylim=(-10.8, 2.6))
                        ax.tick_params(labelsize=9)
            text = '共同重访' if scene == 'revisit' else '相似通道'
            row[0].text(-.19, .50, text, transform=row[0].transAxes, rotation=90, ha='center', va='center', weight='bold')
        map_legend(fig)
        self.save(fig, '14_slam_map_comparison', '回环选择对占据地图的影响',
                  f'种子 {self.seed}。地图由各自的雷达和估计轨迹重建，合图用于结项评估。')

    def outcomes(self):
        fig, (left, middle, right) = plt.subplots(1, 3, figsize=(14.1, 5.3), gridspec_kw={'width_ratios': [1, 1, 1.03]})
        fig.subplots_adjust(left=.069, right=.966, top=.76, bottom=.223, wspace=.32)
        for ax, robot in zip((left, middle), (1, 2), strict=True):
            series = [(self.subset('revisit', 'vote'), f'r{robot}_odom_ate_m'),
                      (self.subset('revisit', 'vote'), f'r{robot}_local_ate_m'),
                      (self.subset('revisit', 'single'), f'r{robot}_final_ate_m'),
                      (self.subset('revisit', 'vote'), f'r{robot}_final_ate_m')]
            for j, (group, metric) in enumerate(series):
                values = [row[metric] for row in group if row[metric] is not None]
                color = ('#567385', '#5479A4', SINGLE, VOTE)[j]
                ax.scatter(j + np.linspace(-.095, .095, len(values)), values, s=27, color=color, alpha=.75)
                if values:
                    ax.hlines(np.median(values), j-.16, j+.16, colors=color, lw=2.1)
            ax.set_xticks(range(4), ['里程计', '局部匹配', '单回环', '共识'])
            trend_axes(ax, f'R{robot} · 共同重访', '', '轨迹位置 ATE / m')
        for i, scene in enumerate(('revisit', 'alias')):
            for j, (mode, color) in enumerate(zip(('single', 'vote'), (SINGLE, VOTE), strict=True)):
                rows = self.subset(scene, mode)
                count = sum(row['false_edges'] > 0 for row in rows)
                right.bar(i + (j-.5)*.28, count, width=.24, color=color, label=MODE_LABELS[j] if not i else None)
                right.text(i + (j-.5)*.28, count+.14, str(count), ha='center', color=color, fontsize=10)
        right.set_xticks([0, 1], ['共同重访', '相似通道'])
        right.set(ylim=(0, 5.9), yticks=range(6))
        trend_axes(right, '错误回环进入位姿图', '', '含误接收的运行数')
        right.legend(loc='upper left', fontsize=8)
        self.save(fig, '15_slam_error_and_false_acceptance', '轨迹误差与错误回环接收',
                  '每组 5 个配对种子。前两栏圆点为单次运行，横线为中位数。')

    def network(self):
        folder = self.trial('revisit', 'outage')
        history = read_rows(folder / 'observations.csv')
        metrics = json.loads((folder / 'metrics.json').read_text(encoding='utf-8'))
        outage = [int(row['round']) for row in history if row['online'] == 'False']
        accepted = metrics['accepted_round']
        fig, (left, right) = plt.subplots(1, 2, figsize=(12.7, 5.7))
        fig.subplots_adjust(left=.079, right=.967, top=.76, bottom=.18, wspace=.30)
        for i in (1, 2):
            left.step([int(row['round']) for row in history], [int(row[f'robot_{i}_known_cells']) for row in history],
                      where='post', lw=1.8, c=ROBOTS[i-1], label=f'R{i}')
        left.axvspan(outage[0], outage[-1] + 1, color='#E5A879', alpha=.24, label='链路中断')
        left.axvline(accepted, ls='--', color=MUTED, lw=1.)
        left.set_xlim(0, accepted + .7)
        trend_axes(left, '断链期间各机仍更新本地地图', '实验轮次', '本地已知栅格数')
        left.legend(loc='lower right', fontsize=9)
        for mode, label, color in [('vote', '正常通信', '#3D65A1'), ('outage', '恢复后优化', SINGLE)]:
            trace = read_rows(self.trial('revisit', mode) / 'optimization.csv')
            right.plot([int(row['round']) for row in trace], [100 * float(row['boundary_rmse_m']) for row in trace],
                       'o-', c=color, ms=3, lw=1.6, label=label)
        trend_axes(right, '回环约束的平移残差', '实验轮次', '边界位置残差 RMSE / cm')
        right.legend(loc='upper right', fontsize=9)
        self.save(fig, '16_slam_outage_recovery', '点对点断链与恢复',
                  f'共同重访 · 种子 {self.seed}。第 {outage[0]}–{outage[-1]} 轮断链，第 {accepted} 轮恢复并形成共识。')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--out', type=Path)
    parser.add_argument('--font', type=Path)
    args = parser.parse_args()
    out = args.out or args.run / 'figures'
    out.mkdir(exist_ok=False)
    style(args.font)
    figures = SlamFigures(args.run, out)
    for plot in (figures.trajectories, figures.loop_evidence, figures.maps, figures.outcomes, figures.network):
        plot()
    print(out)


if __name__ == '__main__':
    main()
