# 双机纸箱迷宫协同探索

原始理想条件实验归档。当前结项数据见[成簇雷达复跑报告](../../closure_sparse_lidar.md)。

两台虚拟机器人在无预置地图的实验室内采集二维雷达观测，分别维护局部占据图。服务器利用已知初始相对位姿对齐地图，融合后进行前沿任务分配。结项版本包含独立可运行的二维仿真、对照实验及历史单机证据。

[双机分布式 SLAM 与邻域回环补充实验](closure_distributed_slam.md)在同一纸箱迷宫中单独评估未知初始对齐、里程计漂移和点对点通信，附图 12–16 和对应结果表。
[增强房间对照](../2026-12-01-earlier-room-runs/closure_furnished_lab.md)使用相同策略和随机种子，在有家具、雷达缺测和通信扰动的房间中复测。

## 场景和策略

- 统一使用 9.60 × 7.20 m 的虚拟房间、0.45 × 0.45 m 的纸箱占地和 0.15 m 栅格。折线路线使用三排共 27 个纸箱，分岔通道使用五排共 28 个纸箱。尺寸是本轮仿真设定。原点在平面图左下，横轴向右，纵轴向上。[场景配置](../../../src/go2_exploration/lab_sim/protocol.json) · [布置坐标表](evidence/2026-12-01-dual-lab/carton_positions.csv)
- 单机组使用 R1 的共同起点。双机组使用同一对起点和同一组雷达、运动参数。固定分区组共享地图，前沿目标按房间中线归属。动态组共享地图，按可观测未知区域、路径代价和障碍余量竞标，抑制相近目标，路由阻塞时释放目标。各组使用同一前沿判定和规划流程。
- 模拟雷达为 360°、144 束、2.40 m 量程，回波距离噪声标准差 0.018 m。虚拟底盘每 0.30 s 最多移动一个栅格，每 0.60 s 扫描，每 1.20 s 上报局部地图。R2 局部坐标系相对共享坐标存在 90° 朝向差。地图初始未知，只通过各机扫描更新。
- 每种正常通信策略在每个场景以种子 11、22、33、44、55 各跑一次。每次固定 108 s，覆盖达标后继续留存日志。断链组在分岔通道额外运行 5 次，自 15 s 至 33 s 暂停 R2 上报，R2 用自身地图选择目标，恢复时立即重新上报。正式样本共 35 次。

## 结果

| 布置与通信条件 | 单机 90% 覆盖耗时中位数 | 双机固定分区 | 双机动态分配 |
| --- | ---: | ---: | ---: |
| 折线路线，正常 | 32.4 s | 45.6 s | 34.8 s |
| 分岔通道，正常 | 44.4 s | 18.0 s | 18.0 s |
| 分岔通道，R2 断链 | — | — | 22.8 s |

1. 全部 35 次在 108 s 内达到 90% 观测覆盖。动态组正常通信时，两种布置的最终覆盖率中位数分别为 99.35% 和 99.19%，最终障碍 IoU 中位数分别为 61.20% 和 61.66%。覆盖率描述有无观测，障碍 IoU 衡量占据栅格形状的吻合程度。
2. 折线路线中，动态组 5 个配对均快于固定分区，耗时差中位数为 −12.0 s。动态组 5 个配对均慢于单机，耗时差中位数为 +2.4 s，动态组的总行进距离中位数为 102.0 m，单机为 52.05 m。该布局下，双机能完成协同探索，额外机器人和共享任务没有带来达标提速。
3. 分岔通道中，动态组和固定组 5 次均在 18.0 s 达到 90% 覆盖。动态组对比单机的配对耗时差中位数为 −26.4 s。该布局下，两台机器人的布置与共享地图已足以缩短达标时间，动态分配的附加提速没有在这个指标上体现。
4. 分岔断链组 5 次均达到 90% 覆盖。每次模拟漏收 15 个 R2 地图快照，配对达标耗时增加 3.6–4.8 s，差值中位数为 +4.8 s。25 次双机运行的最小机间中心距离约 0.54 m，包含虚拟环境运动拦截机制。每次运行保留拦截和目标取消计数。

覆盖率的分母是与起点四连通的场景真值空闲格，分子是其中被服务器标为已知的格。占据 IoU 使用场景所有占据格与估计占据格的交并比。栅格内共同观测占比表示两路已知区域的空间重合，数值不直接等于重复任务或重复路程。配对差值逐个种子计算，和两组中位数直接相减可以不同。[结果汇总 CSV](evidence/2026-12-01-dual-lab/summary.csv) · [逐次结果 CSV](evidence/2026-12-01-dual-lab/trials.csv) · [配对差值 CSV](evidence/2026-12-01-dual-lab/paired_differences.csv) · [Excel 结果表](evidence/2026-12-01-dual-lab/双机纸箱迷宫实验结果.xlsx)

## 图件索引

| 图 | 内容与来源 |
| --- | --- |
| [01 纸箱迷宫布置](evidence/2026-12-01-dual-lab/01_carton_maze_layout.png) | 两种仿真布置、两机起点和朝向 |
| [02 双机雷达回波](evidence/2026-12-01-dual-lab/02_simulated_lidar.png) | 分岔通道动态组，种子 11，12.0 s 的合成回波和抽样射线 |
| [03 双机轨迹](evidence/2026-12-01-dual-lab/03_dual_robot_trajectories.png) | 两场景动态组，种子 11，两机起终点及完整轨迹 |
| [04 局部地图与融合地图](evidence/2026-12-01-dual-lab/04_local_and_fused_maps.png) | 场景真值与三张生成地图对照，动态组，种子 11 |
| [05 融合地图演化](evidence/2026-12-01-dual-lab/05_map_evolution.png) | 分岔通道动态组，种子 11，四个时刻的共享地图 |
| [06 覆盖率曲线](evidence/2026-12-01-dual-lab/06_coverage_over_time.png) | 两场景三策略，中位数及四分位区间 |
| [07 策略对照](evidence/2026-12-01-dual-lab/07_strategy_comparison.png) | 达标耗时、最终覆盖率、障碍 IoU、累计距离的逐次分布 |
| [08 通信中断](evidence/2026-12-01-dual-lab/08_link_outage.png) | 正常和断链时的服务器地图覆盖与配对耗时 |
| [09 历史 Go2 双箱点云](evidence/2026-12-01-dual-lab/09_historical_go2_pointcloud.png) | 11 月 18 日单机双箱静止记录，`base_link`，9 帧共筛选 1,648 点。[点云数据来源](evidence/2026-12-01-dual-lab/field_cloud.json) |
| [10 历史 Go2 往返轨迹](evidence/2026-12-01-dual-lab/10_historical_go2_trajectory.png) | 11 月 18 日单机原厂里程计，951 个采样。[现场归档](../../field_results_2026-11-18.md) |

外盘 `figures/11_dual_robot_replay.gif` 回放分岔通道动态组种子 11，左侧显示实际保存的仿真轨迹和雷达回波，右侧从同一批雷达观测重建服务器地图。

## 复现与数据

在本仓库根目录运行，Python 3.10 或更新版本。Windows 上的本批次结果在 `E:/unitree_go2/simulation/dual_robot_lab/archive/2026-12-01-ideal-baselines/closure-2026-12-01/`。Linux 上可选用已验证可写的 Elements 挂载目录。复跑时将目标设为尚未存在的新运行目录，父目录需提前建立。

```bash
python -m pip install -r src/go2_exploration/lab_sim/requirements.txt
python -m src.go2_exploration.lab_sim.run --out /path/to/experiment-drive/reproduction
python -m src.go2_exploration.lab_sim.plots /path/to/experiment-drive/reproduction
python -m src.go2_exploration.lab_sim.replay /path/to/experiment-drive/reproduction
```

绘图可通过 `--font` 指定本地中文字体。`--pilot` 用于以独立种子 7 快速试跑。正式数据以 [运行清单](evidence/2026-12-01-dual-lab/manifest.json)中的代码提交和环境为准。目录 `runs/<运行编号>/` 保存激光观测 `lidar.npz`、坐标变换与地图 `maps.npz`、可供地图查看工具加载的 PGM/YAML、逐时刻指标 `timeseries.csv`、运动轨迹 `trajectory.csv` 和任务事件 `goals.csv`。`figures/` 提供 PNG 与 SVG。仿真坐标采用米，数组首行对应房间下侧，PGM 按图像行序翻转。

历史点云用 `scripts.export_lab_field_context` 在 ROS 2 Humble 下对闭合的历史 SQLite bag 只读提取。归档中的往返记录对应 `2026-11-18_dynamic_go2_replacement_01/outback_slam_01_165956_20897/odometry_trajectory.csv`。绘图入口的 `--field-cloud` 和 `--field-trajectory` 可分别加上这两张历史图。

## 结论适用范围

本轮结果验证了已知初始对齐、理想平面里程计下的双机占据地图融合及任务分配闭环。移动采用二维栅格底盘，通信扰动通过暂停地图快照上报建模。真实实验室尺寸、两台物理 Go2 的定位漂移、硬件网络延迟、步态与停稳距离仍需现场验证。现有两张 Go2 实测图对应此前单机记录。双节点去中心化位姿一致性见补充实验。三维语义重建与自适应步态控制属于其他验证范围。
