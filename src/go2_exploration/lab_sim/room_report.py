"""Compare the furnished-room benchmark to the archived idealized runs."""

import argparse
import json
from pathlib import Path

from matplotlib.patches import Patch, Polygon
import numpy as np

from .model import Lab
from .plots import (Figures, LIGHT, MUTED, NORM, OCCUPANCY, ROBOTS, map_legend, plt, read_rows,
                    show_grid, style, trend_axes)
from .room import RoomLab
from .run import write_csv


SURFACES = {'wall': '#637788', 'partition': '#637788', 'cabinet': '#718F9D', 'table_leg': '#56615C',
            'loose_carton': '#BE9259', 'carton': '#BE9259', 'moving_cart': '#B6533B', 'robot': ROBOTS[1]}


def read_json(path):
    return json.loads(path.read_text(encoding='utf-8'))


def room_geometry(ax, lab, moving=()):
    for obj in [*lab.surfaces, *moving]:
        corners = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]]) * np.array(obj.size) / 2
        c, s = np.cos(obj.yaw), np.sin(obj.yaw)
        corners = corners @ np.array([[c, s], [-s, c]]) + obj.center
        ax.add_patch(Polygon(corners, facecolor=SURFACES[obj.name], edgecolor='white', linewidth=.35, alpha=.88))
    ax.set(xlim=(0, lab.width*lab.resolution), ylim=(0, lab.height*lab.resolution), aspect='equal',
           xlabel='实验室 x / m', ylabel='实验室 y / m')
    ax.grid(color=LIGHT, linewidth=.55)
    ax.set_axisbelow(True)


class RoomFigures(Figures):
    def __init__(self, baseline, room, slam_baseline, room_slam, out):
        self.root = room
        self.out = out
        self.clean = baseline
        self.slam_roots = slam_baseline, room_slam
        self.slam_baseline = read_json(slam_baseline / 'results.json')['trials']
        self.room_slam = read_json(room_slam / 'results.json')['trials']
        self.protocol = read_json(room / 'protocol.json')
        self.seed = self.protocol['seeds'][0]
        self.clean_runs = read_json(baseline / 'results.json')['trials']
        self.room_runs = read_json(room / 'results.json')['trials']

    def run_path(self, root, scene, strategy='auction', network='nominal'):
        return root / 'runs' / f'{scene}__{strategy}__s{self.seed:02d}__{network}'

    def geometry_comparison(self):
        fig, axes = plt.subplots(2, 2, figsize=(12.2, 8.7))
        fig.subplots_adjust(left=.086, right=.973, bottom=.12, top=.82, wspace=.25, hspace=.40)
        for (scene, cfg), (left, right) in zip(self.protocol['scenes'].items(), axes, strict=True):
            old, room = Lab(self.protocol, scene), RoomLab(self.protocol, scene, self.protocol['room'])
            show_grid(left, old, np.where(old.occupied, 100, 0))
            left.set(xlabel='实验室 x / m', ylabel='实验室 y / m')
            left.set_title(f'{cfg["title"]} · 原始栅格场景', loc='left')
            room_geometry(right, room)
            right.set_title(f'{cfg["title"]} · 连续房间布置', loc='left')
            for i, (x, y) in enumerate(room.starts):
                xy = (np.array([x, y])+.5)*room.resolution
                right.scatter(*xy, color=ROBOTS[i], s=42, edgecolors='white', zorder=3)
                right.annotate(f'R{i+1}', xy, xytext=(4, -13), textcoords='offset points', color=ROBOTS[i], fontsize=9)
        handles = [Patch(facecolor=SURFACES[key], label=label) for key, label in
                   [('wall','墙与隔墙'), ('carton','纸箱'), ('cabinet','柜体'), ('table_leg','桌腿')]]
        fig.legend(handles=handles, ncol=4, loc='lower right', bbox_to_anchor=(.97,.031), fontsize=9)
        self.save(fig, '17_furnished_room_layout', '纸箱迷宫与实验室房间布置',
                  '两个场景均保留原有箱列，并加入门洞、非对齐隔墙、柜体和桌腿。房间外框 9.60 × 7.20 m。')

    def scans(self):
        room = RoomLab(self.protocol, 'branches', self.protocol['room'])
        folder = self.run_path(self.root, 'branches')
        fig, axes = plt.subplots(1, 3, figsize=(13.9, 5.6))
        fig.subplots_adjust(left=.076, right=.971, top=.77, bottom=.18, wspace=.29)
        with np.load(folder / 'lidar.npz') as scan:
            for ax, time in zip(axes, (0., 10.2, 18.), strict=True):
                index = np.flatnonzero((scan['robot']==1) & np.isclose(scan['time_s'], time))[0]
                times = scan['time_s']
                peer_index = np.flatnonzero((scan['robot']==2) & np.isclose(times, time))[0]
                origin = np.array([scan['x_m'][index], scan['y_m'][index]])
                peer = (scan['x_m'][peer_index], scan['y_m'][peer_index])
                room_geometry(ax, room, room.moving_obstacles(time, [peer]))
                distance = scan['range_m'][index]
                valid = np.isfinite(distance)
                hit = scan['hit'][index]
                yaw = scan['angle_rad'] + scan['yaw_rad'][index]
                direction = np.column_stack((np.cos(yaw), np.sin(yaw)))
                ends = origin + direction[hit] * distance[hit, None]
                ax.scatter(*ends.T, color=ROBOTS[0], s=13, zorder=3)
                marks = origin + .28 * direction[~valid]
                ax.scatter(*marks.T, color='#BC5F38', s=7, zorder=3, alpha=.7)
                ax.scatter(*origin, s=65, color=ROBOTS[0], edgecolor='white', zorder=4)
                ax.set_title(f'{time:g} s · 有效 {valid.sum()}/{len(valid)} 束', loc='left', pad=9)
        handles = [plt.Line2D([],[],color=color,marker='o',lw=0,label=label) for color,label in
                   [(ROBOTS[0],'有效回波与 R1 位置'),('#BC5F38','缺失束方向')]]
        fig.legend(handles=handles, loc='upper right', bbox_to_anchor=(.97,.885), ncol=2, fontsize=9)
        self.save(fig, '18_lidar_noise_and_gaps', '雷达回波缺失与整帧中断',
                  f'分岔房间 · 双机动态分配 · 种子 {self.seed}。圆周上的橙点标注缺失方向，未作为测距值使用。')

    def maps(self):
        fig, axes = plt.subplots(2, 3, figsize=(12.9, 8.2))
        fig.subplots_adjust(left=.092, right=.978, bottom=.115, top=.80, hspace=.36, wspace=.20)
        for row, scene in zip(axes, self.protocol['scenes'], strict=True):
            lab = RoomLab(self.protocol, scene, self.protocol['room'])
            with (np.load(self.run_path(self.root, scene) / 'maps.npz') as room,
                  np.load(self.run_path(self.clean, scene) / 'maps.npz') as clean):
                images = [np.where(room['truth_occupied'],100,0), clean['fused_final'], room['fused_final']]
                for ax, image, title in zip(row, images, ('房间静态真值','原始场景的生成图','增强房间的生成图'), strict=True):
                    show_grid(ax, lab, image)
                    ax.set_title(title, loc='left', pad=9)
            row[0].text(-.18,.5,lab.scene['title'],transform=row[0].transAxes,rotation=90,ha='center',va='center',weight='bold')
        map_legend(fig)
        self.save(fig, '19_furnished_occupancy_maps', '从扫描重建的实验室占据地图',
                  f'双机动态分配 · 种子 {self.seed} · 108 s。增强图保留墙边毛刺、局部漏测和重复障碍。')

    def coverage(self):
        fig, axes = plt.subplots(1, 2, figsize=(12.6, 5.55), sharey=True)
        fig.subplots_adjust(left=.093, right=.973, top=.77, bottom=.18, wspace=.20)
        for ax, (scene, cfg) in zip(axes, self.protocol['scenes'].items(), strict=True):
            for root, rows, label, color in [(self.clean,self.clean_runs,'原始场景','#466CA3'),
                                             (self.root,self.room_runs,'增强房间','#B75935')]:
                chosen = [row for row in rows if row['scene']==scene and row['strategy']=='auction' and row['network']=='nominal']
                series = [read_rows(root/'runs'/row['run_id']/'timeseries.csv') for row in chosen]
                x = [float(row['time_s']) for row in series[0]]
                data = np.array([[float(row['coverage'])*100 for row in series_i] for series_i in series])
                low, med, high = np.quantile(data, [.25,.5,.75], axis=0)
                ax.fill_between(x,low,high,color=color,alpha=.15,step='post')
                ax.step(x,med,where='post',label=f'{label} · {sum(row["time_to_90_s"] is not None for row in chosen)}/{len(chosen)} 达标',color=color,lw=1.8)
            ax.axhline(90,color=MUTED,linestyle='--',linewidth=.85)
            trend_axes(ax,cfg['title'],'仿真时间 / s','观测覆盖率 / %')
            ax.set(ylim=(0,104),xlim=(0,108))
            ax.legend(loc='lower right', fontsize=9)
        self.save(fig, '20_furnished_exploration_coverage', '房间布置与扰动下的覆盖率对照',
                  '正常通信双机动态组，每组 5 个种子。覆盖率按各自场景静态真值计算。')

    def slam(self):
        fig, (left,right) = plt.subplots(1,2,figsize=(12.6,5.45))
        fig.subplots_adjust(left=.095,right=.97,top=.77,bottom=.192,wspace=.27)
        configs = [(self.slam_baseline,'原始场景','#466CA3'),(self.room_slam,'增强房间','#B75935')]
        for j,(rows,label,color) in enumerate(configs):
            for i,mode in enumerate(('single','vote')):
                group = [row for row in rows if row['scene']=='revisit' and row['mode']==mode]
                values = [row['r2_final_ate_m'] for row in group if row['r2_final_ate_m'] is not None]
                xx = i + (j-.5)*.34
                left.scatter(xx+np.linspace(-.07,.07,len(values)),values,color=color,s=28,alpha=.75,label=label if i==0 else None)
                if values:
                    left.hlines(np.median(values),xx-.11,xx+.11,color=color,lw=2)
                if len(values)<len(group):
                    left.text(xx,.01,f'{len(group)-len(values)} 次未合图',rotation=90,ha='center',va='bottom',color=color,
                              transform=left.get_xaxis_transform(),fontsize=8)
                group = [row for row in rows if row['scene']=='alias' and row['mode']==mode]
                false_count = sum(row['false_edges']>0 for row in group)
                right.bar(xx,false_count,width=.28,color=color,label=label if i==0 else None)
                right.text(xx,false_count+.11,f'{false_count}/{len(group)}',ha='center',color=color,fontsize=9)
        for ax in (left,right):
            ax.set_xticks([0,1],['单侧单回环','双端多帧共识'])
        fig.legend(*left.get_legend_handles_labels(), loc='upper right', bbox_to_anchor=(.97,.885), ncol=2)
        trend_axes(left,'共同重访 · 已合图运行','','R2 位置 ATE / m')
        trend_axes(right,'相似通道 · 误接收运行','','含错误回环的运行数')
        right.set(ylim=(0,5.8),yticks=range(6))
        self.save(fig, '21_furnished_slam_robustness', '分布式 SLAM 在增强房间中的表现',
                  '每组 5 个种子。轨迹误差只统计形成公共坐标的运行，漏合图另作标记。')

    def slam_maps(self):
        fig, axes = plt.subplots(2, 3, figsize=(12.6, 8.5))
        fig.subplots_adjust(left=.094, right=.982, top=.81, bottom=.12, hspace=.36, wspace=.23)
        for row, root, title in zip(axes, self.slam_roots, ('原始场景', '增强房间'), strict=True):
            folder = root / 'runs' / f'revisit__s{self.seed:02d}'
            with np.load(folder/'vote'/'maps.npz') as vote, np.load(folder/'single'/'maps.npz') as single:
                cell = float(vote['cell_m'])
                ox, oy = vote['origin_xy']
                height, width = vote['reference'].shape
                for ax, maps, key, label in zip(row, (vote, single, vote), ('reference', 'merged', 'merged'),
                                                 ('场景静态真值', '单侧单回环地图', '双端多帧共识地图'), strict=True):
                    ax.set_title(label, loc='left', pad=7)
                    if key not in maps:
                        ax.set(xticks=[], yticks=[])
                        ax.text(.5,.5,'本次未形成公共地图',ha='center',transform=ax.transAxes)
                        continue
                    ax.imshow(maps[key], origin='lower', cmap=OCCUPANCY, norm=NORM, interpolation='none',
                              extent=(ox, ox+width*cell, oy, oy+height*cell))
                    ax.set(xlim=(-2.0,8.0), ylim=(-10.8,2.4))
                    ax.tick_params(labelsize=9)
            row[0].text(-.19,.5,title,transform=row[0].transAxes,rotation=90,ha='center',va='center',weight='bold')
        map_legend(fig)
        self.save(fig, '22_furnished_slam_maps', '未知初始对齐下的房间合图',
                  f'共同重访 · 种子 {self.seed}。增强房间的合图保留定位漂移导致的墙体偏移、叠影和观察缺口。')


def compare(data, fields, value, method, extra):
    for key in dict.fromkeys(tuple(row[field] for field in fields) for row in data):
        group = [row for row in data if tuple(row[field] for field in fields)==key]
        measured = [row[value] for row in group if row[value] is not None]
        yield dict(zip(fields,key), runs=len(group), **method(group),
                   **{extra: float(np.median(measured)) if measured else None})


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    for field in ('baseline','room','slam_baseline','room_slam','out'):
        parser.add_argument(field,type=Path)
    parser.add_argument('--font',type=Path)
    args=parser.parse_args()
    args.out.mkdir(exist_ok=False)
    style(args.font)
    plots=RoomFigures(args.baseline,args.room,args.slam_baseline,args.room_slam,args.out)
    plots.geometry_comparison()
    plots.scans()
    plots.maps()
    plots.coverage()
    plots.slam()
    plots.slam_maps()
    explore=[]
    slam=[]
    for profile, rows, slam_rows in [('baseline',plots.clean_runs,plots.slam_baseline),('furnished',plots.room_runs,plots.room_slam)]:
        for row in compare(rows,('scene','strategy','network'),'final_occupied_iou',
                           lambda group: dict(reached_90=sum(row['time_to_90_s'] is not None for row in group),
                                              final_coverage_median=float(np.median([row['final_coverage'] for row in group])),
                                              final_free_recall_median=float(np.median([row['final_free_recall'] for row in group]))),
                           'occupied_iou_median'):
            explore.append(dict(profile=profile,**row))
        for row in compare(slam_rows,('scene','mode'),'r2_final_ate_m',
                           lambda group: dict(aligned=sum(row['accepted_edges']>0 for row in group),
                                              false_runs=sum(row['false_edges']>0 for row in group)),
                           'r2_ate_median_m'):
            slam.append(dict(profile=profile,**row))
    write_csv(args.out/'exploration_comparison.csv',explore)
    write_csv(args.out/'slam_comparison.csv',slam)


if __name__=='__main__':
    main()
