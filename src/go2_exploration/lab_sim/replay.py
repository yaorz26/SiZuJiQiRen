"""Replay the nominal branches trial from its archived trajectories and lidar ranges."""

import argparse
import json
from pathlib import Path

from matplotlib.animation import FuncAnimation, PillowWriter
import numpy as np

from .model import Lab, Lidar, LocalMap, occupancy
from .plots import INK, MUTED, ROBOTS, geometry, map_legend, plt, read_rows, show_grid, style
from .simulate import Simulation


def reconstruct(folder, protocol, lab):
    lidar = Lidar(lab, protocol)
    locals_ = [LocalMap(lab, frame) for frame in lab.frames]
    scan_by_robot = {}
    frames = []
    last_snapshot = -1
    with np.load(folder / 'lidar.npz') as data:
        for i, (time, robot) in enumerate(zip(data['time_s'], data['robot'], strict=True)):
            pose = np.array([data['x_m'][i], data['y_m'][i]])
            position = tuple(np.floor(pose / lab.resolution).astype(int))
            yaw = data['yaw_rad'][i]
            heading = round(yaw * 2 / np.pi) % 4
            ranges, hit = data['range_m'][i], data['hit'][i]
            lidar.observe(locals_[robot - 1], position, heading, ranges, hit)
            theta = lidar.angles[hit] + yaw
            endpoints = pose + ranges[hit, None] * np.stack((np.cos(theta), np.sin(theta)), axis=1)
            scan_by_robot[robot] = pose, endpoints
            tick = round(time / protocol['tick_s'])
            if robot == len(locals_) and tick % protocol['share_period_ticks'] == 0:
                grid = occupancy(sum(mapping.project() for mapping in locals_))
                frames.append((time, grid, dict(scan_by_robot)))
                last_snapshot = tick
    if last_snapshot != protocol['duration_ticks']:
        raise ValueError('Replay requires a final shared snapshot at the end of the trial')
    with np.load(folder / 'maps.npz') as saved:
        np.testing.assert_array_equal(frames[-1][1], saved['fused_final'])
    return frames


def furnished_frames(folder, protocol, seed):
    """Replay delayed fusion deterministically and verify it matches the archived trial."""
    sim = Simulation(protocol, 'branches', 'auction', seed)
    frames = []

    def sample(tick, grid):
        if tick % protocol['share_period_ticks'] and tick != protocol['duration_ticks']:
            return
        observations = {}
        for _, robot, x, y, yaw, ranges, hit in sim.scans[-len(sim.robots):]:
            theta = sim.lidar.angles[hit] + yaw
            xy = np.array([x, y])
            points = xy + ranges[hit, None] * np.stack((np.cos(theta), np.sin(theta)), axis=1)
            observations[robot] = xy, points
        frames.append((sim.time, grid, observations))

    metrics = json.loads((folder / 'metrics.json').read_text(encoding='utf-8'))
    if sim.run(sample) != {name: value for name, value in metrics.items() if name != 'run_id'}:
        raise ValueError('Replayed metrics differ from the archived room trial')
    with np.load(folder / 'maps.npz') as saved:
        np.testing.assert_array_equal(frames[-1][1], saved['fused_final'])
    with np.load(folder / 'lidar.npz') as saved:
        np.testing.assert_array_equal(np.array([row[-2] for row in sim.scans], dtype=np.float32), saved['range_m'])
        np.testing.assert_array_equal(np.array([row[-1] for row in sim.scans]), saved['hit'])
    return sim.lab, frames


def render(root, out):
    protocol = json.loads((root / 'protocol.json').read_text(encoding='utf-8'))
    manifest = json.loads((root / 'manifest.json').read_text(encoding='utf-8'))
    seed = manifest['seeds'][0]
    folder = root / 'runs' / f'branches__auction__s{seed:02d}__nominal'
    room = protocol.get('room')
    if room:
        lab, frames = furnished_frames(folder, protocol, seed)
    else:
        lab = Lab(protocol, 'branches')
        frames = reconstruct(folder, protocol, lab)
    coverage = {float(r['time_s']): float(r['coverage']) for r in read_rows(folder / 'timeseries.csv')}
    original = read_rows(folder / 'trajectory.csv')
    tracks = [np.array([(float(r['time_s']), float(r['x_m']), float(r['y_m'])) for r in original
                        if int(r['robot']) == i]) for i in (1, 2)]

    fig, (left, right) = plt.subplots(1, 2, figsize=(11.2, 6))
    fig.subplots_adjust(left=.085, right=.965, top=.80, bottom=.15, wspace=.21)
    title = '增强房间双机协同探索回放' if room else '纸箱迷宫双机协同探索回放'
    fig.text(.045, .956, title, fontsize=20, fontweight='bold', va='top')
    fig.text(.047, .885, f'分岔通道  /  动态分配  /  种子 {seed}', color=MUTED, fontsize=10)
    clock = fig.text(.958, .887, '', ha='right', fontweight='bold', color=INK, fontsize=11)
    footer = ('二维仿真  /  每帧推进 1.2 s  /  延迟融合复跑与归档数据核对一致' if room else
              '二维仿真  /  每帧推进 1.2 s 仿真时间  /  回波和轨迹来自保存的日志')
    fig.text(.047, .024, footer,
             color=MUTED, fontsize=9)
    geometry(left, lab)
    left.set_title('机器人轨迹与当前回波', loc='left', pad=9)
    show_grid(right, lab, frames[0][1])
    right.set_title('服务器融合占据图', loc='left', pad=9)
    map_legend(fig)
    raster = right.images[0]
    lines = [left.plot([], [], lw=1.6, color=color, label=f'R{i}')[0] for i, color in enumerate(ROBOTS, 1)]
    points = [left.scatter([], [], s=54, color=color, edgecolors='white', zorder=4) for color in ROBOTS]
    returns = [left.scatter([], [], s=9, color=color, alpha=.60, edgecolors='none') for color in ROBOTS]
    cart = left.scatter([], [], marker='s', s=32, color='#A34C38', edgecolors='white', zorder=4,
                        label='动态推车') if room else None
    left.legend(loc='upper right', ncol=2, fontsize=9)

    def update(index):
        time, grid, observations = frames[index]
        clock.set_text(f'{time:05.1f} s   ·   覆盖率 {coverage[time]:.1%}')
        raster.set_data(grid)
        if cart is not None:
            cart.set_offsets(np.array([surface.center for surface in lab.moving_obstacles(time)]).reshape(-1, 2))
        for i, track in enumerate(tracks):
            positions = track[track[:, 0] <= time, 1:]
            lines[i].set_data(*positions.T)
            position, hits = observations[i + 1]
            points[i].set_offsets(position[None, :])
            returns[i].set_offsets(hits)

    indices = list(range(len(frames))) + [len(frames) - 1] * 6
    animation = FuncAnimation(fig, update, frames=indices, interval=1000 / 6, repeat=False)
    animation.save(out, writer=PillowWriter(fps=6), dpi=95)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--out', type=Path)
    parser.add_argument('--font', type=Path)
    args = parser.parse_args()
    out = args.out or args.run / 'figures' / '11_dual_robot_replay.gif'
    if out.exists():
        parser.error('choose a new output path')
    style(args.font)
    render(args.run, out)
    print(out)


if __name__ == '__main__':
    main()
