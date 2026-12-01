# 双机雷达断线与斜向横摆展示

本页保留原报告与图表。当前实验入口见[成簇雷达复跑报告](../../closure_sparse_lidar.md)，原始数据目录及校验记录见[归档索引](README.md)。

在增强纸箱迷宫中，雷达分别为每台机器人模拟缓慢测距漂移、角度漂移和间歇性断线。设定测距偏差上限为 4.2 cm、角度偏差上限约 0.92°，单次断线持续 0.8–2.1 s。漂移状态逐帧变化。断线帧全部缺测，恢复后继续输出，建图时跳过缺测束。探索的双机地图链路另有独立的断链条件。[房间与扰动参数](../../../src/go2_exploration/lab_sim/gait_room_profile.json)

运动沿原规划格点行进，机身在每步有前后和左右两个方向的连续坐标偏移，以及小幅朝向摆动。设定的横向和纵向幅值分别为 3.6 cm 和 1.7 cm，朝向幅值约 1.6°。探索中，激光采样和碰撞检查使用有横摆的仿真位置，建图使用叠加定位误差后的估计位姿。SLAM 的预设采集路径也使用同一横摆模型。图中直行段横轴与纵轴尺度不同，便于看清厘米级偏移。

## 答辩展示案例

| 展示案例 | 运行编号 | 雷达断线帧合计 | 展示结果 |
| --- | --- | ---: | --- |
| [常态链路探索](evidence/2026-12-01-lidar-gait/01_gait_exploration.png) | `branches__auction__s11__nominal` | 25 | 39.9 s 达到 90% 覆盖，最终覆盖 96.8% |
| [断链下协同探索](evidence/2026-12-01-lidar-gait/02_gait_exploration_outage.png) | `branches__auction__s11__outage` | 25 | 38.4 s 达到 90% 覆盖，最终覆盖 96.5% |
| [共同重访 SLAM](evidence/2026-12-01-lidar-gait/03_gait_distributed_slam.png) | `revisit__s11/vote` | 10 | 接收 8 条正确回环，R2 轨迹误差 1.01 m，障碍 IoU 9.0% |

探索案例先要求双机都移动、发生雷达断线、在 108 s 内达到 90% 观测覆盖。再于分岔房间动态分配的常态链路和地图断链两组内分别按障碍 IoU、最终覆盖率、达标时间排序。两组分开筛选，都选到种子 11。共同重访 SLAM 先要求实际发生雷达断线、至少一条正确回环且无误接收，再按 R2 轨迹误差优先排序。[选择记录](evidence/2026-12-01-lidar-gait/selection.json) · [展示结果表](evidence/2026-12-01-lidar-gait/selected_trials.csv)

本批共有 35 次探索和 25 次分布式 SLAM。探索有 32 次达标。共同重访种子 33 的多帧共识在常态与断链配对中均接收了 2 条不满足评估门限的回环。三个展示例用于说明行为和地图形态，汇总统计使用全部试次。

## 数据与复现

Elements 盘 `unitree_go2/simulation/dual_robot_lab/` 下，`gait-exploration-2026-12-01` 和 `gait-slam-2026-12-01` 保存原始结果、日志、轨迹与地图，`gait-showcase-2026-12-01` 保存三张 PNG、SVG 和展示结果表。探索的 `lidar_status.csv` 包含逐机器人逐帧接通状态及漂移量，`trajectory.csv` 记录格点中心和偏移后的位置。分布式 SLAM 的 `observations.npz` 保存有效束和同类雷达状态。[探索代码清单](evidence/2026-12-01-lidar-gait/exploration_manifest.json) · [SLAM 代码清单](evidence/2026-12-01-lidar-gait/slam_manifest.json)

```bash
python -m src.go2_exploration.lab_sim.run --room-profile src/go2_exploration/lab_sim/gait_room_profile.json --out /path/to/gait-exploration
python -m src.go2_exploration.lab_slam.run --room-profile src/go2_exploration/lab_sim/gait_room_profile.json --out /path/to/gait-slam
python -m src.go2_exploration.lab_sim.gait_showcase /path/to/gait-exploration /path/to/gait-slam /path/to/showcase
```

本批仍为二维仿真，横摆与断线参数用于模拟可重复的扰动，物理步态和真实传感器参数需在现场另测。[增强房间主报告](closure_furnished_lab.md)
