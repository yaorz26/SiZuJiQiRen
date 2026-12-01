# 增强纸箱迷宫复跑 · 双机探索与分布式 SLAM

结项主验收为双机在实验室纸箱迷宫中的二维协同探索。本批保留 9.60 × 7.20 m 虚拟实验室的隔墙、门洞、柜子、桌腿、纸箱摆放偏差和移动推车，复跑折线与分岔两种布局。辅验收在分岔房间用预设路径分别采集两机数据，验证分布式 SLAM、邻域回环匹配与多帧投票共识。以下性能指标来自仿真，历史 Go2 录包用于对照雷达回波形态。[房间与传感器配置](../src/go2_exploration/lab_sim/sparse_room_profile.json) · [历史现场记录](field_results_2026-11-18.md) · [早期仿真归档](archive/2026-12-01-earlier-room-runs/README.md)

## 雷达和运动模型

单帧只在少数相邻方位生成成簇回波，采样方位随时间移动。遮挡、入射角、障碍高度和机身横滚、俯仰影响回波能否落入高度切片。每个 0.6 s 窗口包含 9 个原始帧，做近似运动补偿后再转成建图用的二维距离扫描。缺测方向保留未知，模型保留缓慢测距和角度漂移、持续约 0.5–1.7 s 的随机传感器断线，以及格点路线上的前后和左右横摆。地图通信中断独立于雷达断线。

从两份 Go2 双纸箱录包重新读取 `/utlidar/cloud_base`，和仿真使用相同的 0.20–2.40 m 水平范围、`[-0.20, 1.00] m` 高度切片和 5° 方位扇区。仿真统计取首个采样窗口之后的接通帧，保留接通但没有有效点的帧。

| 来源 | 帧数 | 每帧点数 P10 / P50 / P90 | 每帧有回波扇区数 P10 / P50 / P90 |
| --- | ---: | ---: | ---: |
| Go2 静止录包 | 926 | 50 / 67 / 105 | 5 / 7 / 9 |
| Go2 行进录包 | 995 | 57 / 95 / 129 | 7 / 10 / 16 |
| 协同探索仿真 | 94,851 | 16 / 42 / 67 | 3 / 7 / 9 |
| 分布式 SLAM 仿真 | 8,586 | 19 / 43 / 67 | 4 / 7 / 9 |

仿真逐帧有回波的方位数接近这份静止录包，单帧密度仍低于两份录包，行进实测的回波也覆盖更多方位。两种录包来自真实双纸箱场景，仿真来自带家具的纸箱迷宫。比较衡量高度切片后的稀疏程度，断线频率和激光扫描机构仍采用仿真设定。[帧分布表](evidence/2026-12-01-sparse-lidar/lidar_frame_distribution.csv) · [实测数据来源与校验](evidence/2026-12-01-sparse-lidar/go2_field_reference.json)

## 主验收 · 双机二维协同探索

五个随机种子各跑完七组，共 35 次，30 次在 108 s 内达到 90% 观测覆盖。覆盖率按可达真值空闲格中已有观测的比例计算，障碍 IoU 另行衡量占据格与真值的重合程度。表中达标时间只统计该组成功试次。

| 布置 | 策略与链路 | 达标次数 | 达标时间中位数 | 最终覆盖率中位数 | 障碍 IoU 中位数 |
| --- | --- | ---: | ---: | ---: | ---: |
| 折线 | 单机 | 4/5 | 72.0 s | 98.4% | 41.3% |
| 折线 | 双机固定分区 | 4/5 | 93.3 s | 92.2% | 46.3% |
| 折线 | 双机动态分配 | 5/5 | 78.9 s | 99.4% | 49.6% |
| 分岔 | 单机 | 4/5 | 84.0 s | 98.1% | 41.4% |
| 分岔 | 双机固定分区 | 4/5 | 41.55 s | 96.9% | 46.1% |
| 分岔 | 双机动态分配 | 5/5 | 42.3 s | 97.1% | 46.1% |
| 分岔 | 双机动态分配、地图断链 | 4/5 | 39.9 s | 97.1% | 45.3% |

分岔常态下，动态分配组在双方都达标的四个种子中均比单机更快，和固定分区组共达标的四个种子耗时相同。断链组种子 22 最终覆盖 74.1%，同种子常态组达到 98.9%。两种链路的达标时间中位数来自不同试次，配对结果中有快有慢。[探索汇总](evidence/2026-12-01-sparse-lidar/exploration_summary.csv) · [35 次逐次结果](evidence/2026-12-01-sparse-lidar/exploration_trials.csv) · [按种子配对差值](evidence/2026-12-01-sparse-lidar/exploration_paired_differences.csv)

## 辅验收 · 分布式 SLAM 与邻域回环投票

同一条采集路线和同一种子复用原始观测，比较单回环和双端多帧共识。共同重访场景另外复跑通信中断，共 10 份双机观测、25 个策略试次。R2 绝对轨迹误差在公共坐标系内计算，未达成对齐时留空。

| 场景 | 策略 | 对齐次数 | 正确 / 错误回环累计 | R2 轨迹误差中位数 | 占据 IoU 中位数 |
| --- | --- | ---: | ---: | ---: | ---: |
| 共同重访 | 单回环 | 5/5 | 5 / 0 | 0.880 m | 10.7% |
| 共同重访 | 多帧共识 | 5/5 | 39 / 1 | 0.820 m | 12.0% |
| 共同重访 | 多帧共识、通信中断 | 5/5 | 39 / 1 | 0.820 m | 12.0% |
| 相似通道 | 单回环 | 5/5 | 0 / 5 | 7.880 m | 8.9% |
| 相似通道 | 多帧共识 | 0/5 | 0 / 0 | — | — |

相似通道组中，多帧共识在五次都拒绝错误合图。共同重访种子 33 在常态和断链回放中各接收同一条错误回环。共同重访的五个断链试次均在第 13 轮恢复后接收回环，常态组在第 9 轮接收。两个链路条件下，同种子的最终轨迹和地图一致。这个结果支持将共识作为回环筛选证据，建图精度以轨迹误差和障碍 IoU 单独报告。[SLAM 汇总](evidence/2026-12-01-sparse-lidar/slam_summary.csv) · [25 次逐次结果](evidence/2026-12-01-sparse-lidar/slam_trials.csv)

## 三个答辩展示样例

| 图件 | 试次 | 可展示内容 |
| --- | --- | --- |
| [双机探索、点云与地图](evidence/2026-12-01-sparse-lidar/01_sparse_exploration.png) | `branches__auction__s11__nominal` | 40.8 s 达到 90%，最终覆盖 97.1%。同一窗口单帧 45 点，9 帧叠加 386 点。包含房间轨迹、15 cm 在线融合图及 3 cm 离线重投影。 |
| [断链下双机探索](evidence/2026-12-01-sparse-lidar/02_sparse_exploration_outage.png) | `branches__auction__s55__outage` | 40.2 s 达到 90%，最终覆盖 98.4%。包含独立的雷达断线、漂移、地图链路中断与斜向横摆。 |
| [分布式 SLAM 和回环共识](evidence/2026-12-01-sparse-lidar/03_sparse_distributed_slam.png) | `revisit__s11/vote` | 8 条正确回环、0 条误接收，R2 轨迹误差 0.55 m，占据 IoU 18.6%。图中保留合图错位。 |

探索图从分岔动态分配的常态和断链两组各选一例，要求两机均移动、出现雷达断线并达到 90% 覆盖，按障碍 IoU、覆盖率、达标时间和种子排序。SLAM 图从共同重访多帧共识组挑选，要求有正确回环、无误接收且出现雷达断线，按 R2 误差、IoU 和种子排序。3 cm 图使用两机的二维扫描和日志估计位姿离线重新栅格化，包含独立的栅格文件。在线算法和评价均使用 15 cm 栅格。[展示结果表](evidence/2026-12-01-sparse-lidar/selected_trials.csv) · [选择记录](evidence/2026-12-01-sparse-lidar/selection.json)

## 数据和复现

Elements 盘 `unitree_go2/simulation/dual_robot_lab/` 下，`sparse-exploration-2026-12-01` 和 `sparse-slam-2026-12-01` 保存完整日志、雷达、轨迹和生成地图。`sparse-showcase-2026-12-01` 保存三个案例的 PNG、SVG、3 cm 栅格和分析表。`sparse-pilot-*` 是独立种子 7 的试跑目录。探索和 SLAM 都完整重复了一遍，除记录不同输出命令的清单外，674 个结果文件逐字节一致，32 项项目测试通过。[复跑核验](evidence/2026-12-01-sparse-lidar/verification.json) · [探索清单](evidence/2026-12-01-sparse-lidar/exploration_manifest.json) · [SLAM 清单](evidence/2026-12-01-sparse-lidar/slam_manifest.json)

`lidar_raw.npz` 按帧存机身坐标点云、时间、机器人编号、连接状态、姿态和近似补偿变换。第 `i` 帧的点为 `xyz_m[offsets[i]:offsets[i+1]]`。探索的 `lidar.npz` 与 SLAM 的 `observations.npz` 存建图使用的 0.6 s 二维扫描，缺测距离为 NaN。正式种子为 11、22、33、44、55。

```bash
python -m src.go2_exploration.lab_sim.run --room-profile src/go2_exploration/lab_sim/sparse_room_profile.json --out /path/to/sparse-exploration
python -m src.go2_exploration.lab_slam.run --room-profile src/go2_exploration/lab_sim/sparse_room_profile.json --out /path/to/sparse-slam
# In a ROS 2 Humble environment, rebuild the field reference from the two DB3 paths in the manifest.
python -m src.go2_exploration.lab_sim.field_lidar_reference /path/to/static.db3 /path/to/moving.db3 /path/to/go2_field_reference.npz
python -m src.go2_exploration.lab_sim.sparse_showcase /path/to/sparse-exploration /path/to/sparse-slam /path/to/showcase --field /path/to/go2_field_reference.npz
```
