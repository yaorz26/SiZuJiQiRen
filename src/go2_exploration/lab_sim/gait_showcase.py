"""Select up to three recorded cases and render their geometry and sensor logs."""

import argparse
import json
from pathlib import Path

from matplotlib.lines import Line2D
import numpy as np

from .plots import (MUTED, NORM, OCCUPANCY, ROBOTS, geometry, map_legend, plt, read_rows, save_figure,
                    show_grid, style, trend_axes)
from .room import RoomLab
from .run import write_csv, write_json


EXPLORATION_CASES = (('nominal', '常态链路探索'), ('outage', '断链下协同探索'))


def data(root):
    return json.loads((root / 'results.json').read_text(encoding='utf-8'))['trials']


def examples(exploration, slam):
    for network, label in EXPLORATION_CASES:
        group = [row for row in exploration if row['scene'] == 'branches' and row['strategy'] == 'auction'
                 and row['network'] == network]
        eligible = [row for row in group if row['time_to_90_s'] is not None and row['lidar_offline_scans'] > 0
                    and row['robot_1_distance_m'] > 0 and row['robot_2_distance_m'] > 0]
        if eligible:
            best = max(eligible, key=lambda r: (r['final_occupied_iou'], r['final_coverage'], -r['time_to_90_s'], -r['seed']))
            yield label, best
    eligible = [row for row in slam if row['scene'] == 'revisit' and row['mode'] == 'vote'
                and row['correct_edges'] > 0 and row['false_edges'] == 0 and row['lidar_offline_scans'] > 0]
    if eligible:
        best = min(eligible, key=lambda r: (r['r2_final_ate_m'], -r['map_occupied_iou'], r['seed']))
        yield '共同重访 SLAM', best


def longest_straight(trajectory):
    """Find the longest contiguous same-direction segment of logged waypoints."""
    best = None
    for robot in (1, 2):
        rows = [row for row in trajectory if int(row['robot']) == robot]
        planned = np.array([(float(r['nominal_x_m']), float(r['nominal_y_m'])) for r in rows])
        moved = np.r_[True, np.any(np.diff(planned, axis=0) != 0, axis=1)]
        planned = planned[moved]
        actual = np.array([(float(r['x_m']), float(r['y_m'])) for r in rows])[moved]
        if len(planned) < 2:
            continue
        delta = np.diff(planned, axis=0)
        headings = np.round(delta / np.linalg.norm(delta, axis=1)[:, None]).astype(int)
        changes = np.flatnonzero(np.any(np.diff(headings, axis=0) != 0, axis=1)) + 1
        for start, stop in zip(np.r_[0, changes], np.r_[changes, len(headings)], strict=True):
            if best is None or stop - start > best[0]:
                segment = slice(start, stop + 1)
                best = stop - start, robot, planned[segment], actual[segment], headings[start]
    return best


def health(axes, signals):
    for i, (time, distance, angle, beams) in enumerate(signals):
        color = ROBOTS[i]
        axes[0].plot(time, distance * 100, lw=1.35, color=color)
        axes[1].plot(time, np.rad2deg(angle), lw=1.35, color=color)
        axes[2].step(time, beams, where='post', lw=.85, color=color, label=f'R{i+1}', alpha=.82)
        axes[2].scatter(time[beams == 0], np.full((beams == 0).sum(), 3 + i * 6), s=16, color=color, zorder=3)
    for ax, title, unit in zip(axes, ('测距漂移', '角度漂移', '有效束数与断线'), ('测距偏差 / cm', '角度偏差 / °', '有效束数'), strict=True):
        trend_axes(ax, title, '扫描采集时间 / s', unit)
    axes[2].set_ylim(-5, 151)


def plot_exploration(root, row, label, name, out):
    folder = root / 'runs' / row['run_id']
    protocol = json.loads((root / 'protocol.json').read_text(encoding='utf-8'))
    lab = RoomLab(protocol, row['scene'], protocol['room'])
    trace = read_rows(folder / 'trajectory.csv')
    signals = []
    for i in (1, 2):
        values = [r for r in read_rows(folder / 'lidar_status.csv') if int(r['robot']) == i]
        signals.append(np.array([[float(r[k]) for k in ('time_s','range_bias_m','bearing_bias_rad','valid_beams')]
                                 for r in values]).T)
    fig, axes = plt.subplots(2, 3, figsize=(14.9, 9.2))
    fig.subplots_adjust(left=.075, right=.973, top=.79, bottom=.13, wspace=.37, hspace=.56)
    a,b,c,d,e,f = axes.ravel()
    geometry(a, lab)
    for robot in (1, 2):
        track = np.array([(float(r['x_m']),float(r['y_m'])) for r in trace if int(r['robot']) == robot])
        a.plot(*track.T, lw=1.4, color=ROBOTS[robot-1])
        a.scatter(*track[0], s=27, color=ROBOTS[robot-1], edgecolor='white', zorder=4)
    a.set_title('仿真轨迹与房间布置', loc='left')
    with np.load(folder/'maps.npz') as maps:
        show_grid(b, lab, maps['fused_final'])
    b.set_title('最终融合地图', loc='left')
    result = longest_straight(trace)
    if result is not None:
        _, robot, nominal, actual, heading = result
        lateral = np.array([-heading[1], heading[0]])
        x_nominal = (nominal-nominal[0]) @ heading * 100
        x_actual = (actual-nominal[0]) @ heading * 100
        y_actual = (actual-nominal[0]) @ lateral * 100
        c.plot(x_nominal, np.zeros_like(x_nominal), '--', c=MUTED, lw=1, label='格点中心线')
        c.plot(x_actual,y_actual,'o-',c=ROBOTS[robot-1],lw=1.25,ms=3,label='实际位置')
        c.set_ylim(-5,5)
        c.legend(loc='upper right',fontsize=8)
        trend_axes(c, f'R{robot} 直行段放大 · 斜向横摆', '沿运动方向 / cm', '横向偏移 / cm')
    health((d,e,f), signals)
    if row['network'] == 'outage':
        cfg = protocol['outage']
        start, stop = (cfg[k]*protocol['tick_s'] for k in ('start_tick','end_tick'))
        f.axvspan(start,stop,color='#D5A175',alpha=.2,label='R2 地图链路中断')
        f.legend(loc='lower right',fontsize=8,ncol=2)
    handles = [Line2D([],[],color=color,lw=2,label=f'R{i+1}') for i,color in enumerate(ROBOTS)]
    fig.legend(handles=handles,loc='upper right',bbox_to_anchor=(.974,.885),ncol=2,fontsize=10)
    map_legend(fig)
    save_figure(out, fig, name, label,
                 f'分岔房间 · 种子 {row["seed"]} · 90% 覆盖 {row["time_to_90_s"]:g} s · '
                 f'最终覆盖 {row["final_coverage"]:.1%} · 两机共 {row["lidar_offline_scans"]} 帧断线。',
                 '增强房间二维仿真  /  筛选后的展示样例  /  断线时保留漂移状态，零束帧不参加建图')


def plot_slam(root, row, label, out):
    folder = root / 'runs' / row['run']
    protocol = json.loads((root / 'protocol.json').read_text(encoding='utf-8'))
    fig, axes = plt.subplots(2,3,figsize=(14.9,9.25))
    fig.subplots_adjust(left=.074,right=.974,top=.79,bottom=.13,wspace=.41,hspace=.60)
    a,b,c,d,e,f = axes.ravel()
    with np.load(folder/'estimates.npz') as track:
        for i, color in enumerate(ROBOTS,1):
            a.plot(*track[f'r{i}_reference'][:,:2].T,'--',c='#8897A2',lw=1.,label='仿真真值' if i==1 else None)
            a.plot(*track[f'r{i}'][:,:2].T,c=color,lw=1.6,label=f'R{i} 估计')
        a.set_aspect('equal')
        trend_axes(a,'公共坐标下的优化轨迹','x / m','y / m')
    with np.load(folder/'maps.npz') as maps:
        cell = float(maps['cell_m'])
        ox,oy = maps['origin_xy']
        h,w = maps['reference'].shape
        extent = ox,ox+w*cell,oy,oy+h*cell
        for ax,key,title in [(b,'reference','房间静态真值'),(c,'merged','双机融合图')]:
            ax.imshow(maps[key],extent=extent,origin='lower',cmap=OCCUPANCY,norm=NORM,interpolation='none')
            ax.set(xlim=(-2.,8.),ylim=(-11.,2.5),xlabel='x / m',ylabel='y / m')
            ax.set_title(title,loc='left')
    signals=[]
    with np.load(folder.parent/'observations.npz') as scans:
        for i in (1,2):
            ranges=scans[f'r{i}_ranges']
            signals.append((np.arange(len(ranges))*protocol['scan_period_s'],scans[f'r{i}_range_bias_m'],
                            scans[f'r{i}_bearing_bias_rad'],np.isfinite(ranges).sum(axis=1)))
    health((d,e,f),signals)
    fig.legend(*a.get_legend_handles_labels(),loc='upper right',bbox_to_anchor=(.974,.885),ncol=3,fontsize=9)
    map_legend(fig)
    save_figure(out,fig,'03_gait_distributed_slam',label,
                 f'双端多帧共识 · 种子 {row["seed"]} · 接收 {row["correct_edges"]} 条正确回环 · '
                 f'R2 轨迹误差 {row["r2_final_ate_m"]:.2f} m。',
                 '增强房间二维仿真  /  筛选后的展示样例  /  两机沿各自预设路径采集')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('exploration','slam','out'):
        parser.add_argument(key,type=Path)
    parser.add_argument('--font',type=Path)
    args=parser.parse_args()
    args.out.mkdir(exist_ok=False)
    style(args.font)
    exploration,slam=data(args.exploration),data(args.slam)
    chosen=[]
    for label,row in examples(exploration,slam):
        is_slam='run' in row
        if is_slam:
            plot_slam(args.slam,row,label,args.out)
        else:
            name='01_gait_exploration' if row['network']=='nominal' else '02_gait_exploration_outage'
            plot_exploration(args.exploration,row,label,name,args.out)
        chosen.append(dict(case=label,run_id=row.get('run_id',row.get('run')),seed=row['seed'],
                           lidar_offline_scans=row['lidar_offline_scans'],max_range_drift_m=row['max_range_drift_m'],
                           max_bearing_drift_deg=row['max_bearing_drift_deg'],
                           lateral_offset_m=row.get('max_lateral_offset_m'),t90_s=row.get('time_to_90_s'),
                           final_coverage=row.get('final_coverage'),
                           occupied_iou=row.get('final_occupied_iou',row.get('map_occupied_iou')),
                           r2_ate_m=row.get('r2_final_ate_m'),correct_edges=row.get('correct_edges'),
                           false_edges=row.get('false_edges')))
    if not chosen:
        raise ValueError('No trial met the display criteria')
    write_csv(args.out/'selected_trials.csv',chosen)
    write_json(args.out/'selection.json',dict(exploration_total=len(exploration),slam_total=len(slam),selected=chosen,
                                            exploration_rule='t90 attained, both robots moved, lidar outage; rank by IoU, coverage, t90, seed',
                                            slam_rule='revisit vote, at least one correct loop, zero false loops, lidar outage; rank by R2 ATE, IoU, seed'))


if __name__=='__main__':
    main()
