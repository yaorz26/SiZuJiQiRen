# 增强房间结项实验

本页保留原报告与图表。当前实验入口见[成簇雷达复跑报告](../../closure_sparse_lidar.md)，原始数据目录及校验记录见[归档索引](README.md)。

在 9.60 × 7.20 m 的虚拟实验室中保留原有纸箱迷宫，加入带门洞的隔墙、贴墙柜、桌腿和一只倾斜纸箱。纸箱中心最多偏移 5.5 cm、朝向最多偏转 8°，模拟摆放误差。射线在连续平面几何上计算首次遮挡，建图仍以 0.15 m 栅格表达。[房间参数](../../../src/go2_exploration/lab_sim/room_profile.json) · [场景平面图](evidence/2026-12-01-furnished-lab/17_furnished_room_layout.png)

[雷达间歇断线和斜向横摆展示](closure_lidar_gait.md)使用同一增强房间追加复跑，选取三个表现较好的案例供答辩展示，并保留全量记录供复核。

正式数据为增强房间中的 35 次协同探索与 25 次分布式 SLAM。两套实验均以种子 11、22、33、44、55 重新完整运行，逐字节复核了 594 个结果文件，包括雷达、轨迹、事件、地图、回环记录和结果表。[全量复跑核验](evidence/2026-12-01-furnished-lab/verification.json) · [原始理想场景归档](../2026-12-01-ideal-baselines/README.md)

## 仿真条件

- **观测**。雷达逐束生成测距，随距离增加噪声。引入扫掠期间的位姿变化、随机距离偏差、斜入射漏测、机身遮挡扇区、少量近端虚假回波和两段短时扫描中断。移动推车在指定时间经过房间内部，协同探索中两台机器人也能遮挡彼此。有效无障碍回波与缺测分开编码，缺测束不清空地图。
- **运动**。自主探索使用有限转速、随机短暂停步和有记忆的定位扰动。规划和射线落图使用估计位姿，运动拦截由房间中的真实位置和几何判断。分布式 SLAM 使用两路独立采集轨迹，再按各自关键帧索引回放，加入轻微横摆、短时滑移和相关航向误差。两路回放索引用于协议对照，表示各自采集进度。
- **通信**。协同探索的双机地图快照另加随机丢失概率 7% 和 0–1.5 s 的离散传输延迟，迟到的旧快照会被丢弃。分布式 SLAM 沿用原来的点对点断链协议，以便比较房间和观测变化的影响。

扰动种类参考历史单机录制中的回传间隔、里程计漂移和短暂回波现象。配置量级是本轮压力测试假设，现场精确参数需要专项测量。[历史 Go2 记录](../../field_results_2026-11-18.md)

## 协同探索结果

探索试次的缺测束约占 21%–22%，每次累计缺失 4–8 帧扫描，两机数据分别计帧。每次从未知地图开始，双机使用已知初始相对对齐，服务器融合栅格。固定分区和动态分配两组共享地图，动态组按前沿未知度、路径与障碍余量竞标。

| 房间布置 | 策略 | 达到 90% 覆盖 | 达标耗时中位数 | 最终覆盖率中位数 | 障碍 IoU 中位数 |
| --- | --- | ---: | ---: | ---: | ---: |
| 折线 | 单机 | 3/5 | 68.4 s | 99.5% | 49.2% |
| 折线 | 双机固定分区 | 5/5 | 97.2 s | 91.7% | 49.6% |
| 折线 | 双机动态分配 | 4/5 | 79.05 s | 99.0% | 55.6% |
| 分岔 | 单机 | 5/5 | 76.8 s | 99.4% | 50.1% |
| 分岔 | 双机固定分区 | 5/5 | 36.0 s | 97.8% | 52.6% |
| 分岔 | 双机动态分配 | 5/5 | 36.0 s | 98.0% | 53.8% |
| 分岔 | 双机动态分配，R2 断链 | 5/5 | 37.8 s | 97.6% | 51.2% |

折线场景有三次在 108 s 内未达标。折线单机组的中位耗时来自 3 次成功试次，动态组来自 4 次。分岔常态通信下，双机两种策略的中位耗时相同。分岔断链组与常态动态组配对的耗时差中位数为 +2.1 s，五个配对中有一个更快。覆盖率按真值空闲格是否得到观测计数，障碍 IoU 衡量占据格与真值占据格的重合。[增强房间探索汇总](evidence/2026-12-01-furnished-lab/exploration_summary.csv) · [配对差值](evidence/2026-12-01-furnished-lab/exploration_paired_differences.csv) · [探索实验 Excel](evidence/2026-12-01-furnished-lab/增强房间协同探索实验结果.xlsx)

## 分布式 SLAM 与邻域回环结果

两台机器人用各自预设路径采集雷达和带漂移的里程计，各自维护局部图。共同重访时，双向匹配与多帧几何共识验证跨机约束，双方通过点对点交换边界位姿，各自更新局部位姿图。相似通道组检验是否会把相距约 7.5 m 的两段通道错误对齐。断链组第 5–12 轮丢弃双向消息，第 13 轮恢复。

| 场景和策略 | 形成公共地图 | 正确回环 | 错误回环 | R2 轨迹误差中位数 | 障碍 IoU 中位数 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 共同重访，单侧单回环 | 5/5 | 5 | 0 | 1.467 m | 8.2% |
| 共同重访，双端多帧共识 | 5/5 | 40 | 0 | 1.361 m | 7.3% |
| 共同重访，双端多帧共识加断链 | 5/5 | 40 | 0 | 1.361 m | 7.3% |
| 相似通道，单侧单回环 | 5/5 | 0 | 5 | 7.807 m | 11.4% |
| 相似通道，双端多帧共识 | 0/5 | 0 | 0 | — | — |

断链期间两机继续处理本地观测，恢复后的五组最终地图和轨迹与对应常态组一致。共同重访时，多帧共识组的轨迹误差中位数低于单回环组，但有两次配对误差更高，障碍 IoU 中位数也更低。相似通道拒绝合图时仅保留各自局部地图，公共坐标指标留空。[增强房间 SLAM 汇总](evidence/2026-12-01-furnished-lab/slam_summary.csv) · [SLAM 实验 Excel](evidence/2026-12-01-furnished-lab/增强房间分布式SLAM实验结果.xlsx)

## 与历史场景的对照

| 正常通信双机动态分配 | 原始纸箱场景 | 增强房间 |
| --- | ---: | ---: |
| 折线组达 90% 覆盖 | 5/5 | 4/5 |
| 折线组达标耗时中位数 | 34.8 s | 79.05 s |
| 分岔组达 90% 覆盖 | 5/5 | 5/5 |
| 分岔组达标耗时中位数 | 18.0 s | 36.0 s |
| 分岔组最终障碍 IoU 中位数 | 61.7% | 53.8% |

覆盖率和 IoU 分别按两种布局各自的真值计算。房间几何、传感器和运动条件同时变化，本轮结果反映组合场景的差异。[探索对照表](evidence/2026-12-01-furnished-lab/exploration_comparison.csv)

共同重访中，多帧组 R2 位置误差中位数由 0.339 m 升至 1.361 m，墙体仍有可见偏移。正确验收回环与获得准确的整张占据图需要分别考察。[SLAM 对照表](evidence/2026-12-01-furnished-lab/slam_comparison.csv)

## 结项图件和数据

正式实验图从增强房间原始结果生成。双机探索图包括[房间布置](evidence/2026-12-01-furnished-lab/exploration/01_carton_maze_layout.png)、[雷达回波](evidence/2026-12-01-furnished-lab/exploration/02_simulated_lidar.png)、[双机轨迹](evidence/2026-12-01-furnished-lab/exploration/03_dual_robot_trajectories.png)、[局部与融合地图](evidence/2026-12-01-furnished-lab/exploration/04_local_and_fused_maps.png)、[地图演化](evidence/2026-12-01-furnished-lab/exploration/05_map_evolution.png)、[三种策略覆盖曲线](evidence/2026-12-01-furnished-lab/exploration/06_coverage_over_time.png)、[策略逐次分布](evidence/2026-12-01-furnished-lab/exploration/07_strategy_comparison.png)与[通信中断](evidence/2026-12-01-furnished-lab/exploration/08_link_outage.png)。新版回放见 Elements 增强探索目录的 `figures/11_dual_robot_replay.gif`。

分布式 SLAM 图包括[完整轨迹](evidence/2026-12-01-furnished-lab/slam/12_slam_trajectories.png)、[回环匹配](evidence/2026-12-01-furnished-lab/slam/13_loop_match_evidence.png)、[地图与拒绝合图](evidence/2026-12-01-furnished-lab/slam/14_slam_map_comparison.png)、[逐次误差](evidence/2026-12-01-furnished-lab/slam/15_slam_error_and_false_acceptance.png)与[断链恢复](evidence/2026-12-01-furnished-lab/slam/16_slam_outage_recovery.png)。[历史 Go2 实测](../../field_results_2026-11-18.md)可作为独立的现场证据。

以下图件用于与历史场景对照。

| 图件 | 内容 |
| --- | --- |
| [17 房间布置](evidence/2026-12-01-furnished-lab/17_furnished_room_layout.png) | 原纸箱布局与连续墙体、纸箱、家具对比 |
| [18 雷达回波](evidence/2026-12-01-furnished-lab/18_lidar_noise_and_gaps.png) | 起步时、整帧缺失时、推车经过时的原始扫描 |
| [19 探索生成地图](evidence/2026-12-01-furnished-lab/19_furnished_occupancy_maps.png) | 静态房间真值、原始场景生成图与增强房间生成图 |
| [20 探索覆盖率](evidence/2026-12-01-furnished-lab/20_furnished_exploration_coverage.png) | 两种布置分别比较覆盖曲线和达标次数 |
| [21 SLAM 误差](evidence/2026-12-01-furnished-lab/21_furnished_slam_robustness.png) | 共同重访轨迹误差和相似通道误接收 |
| [22 SLAM 生成地图](evidence/2026-12-01-furnished-lab/22_furnished_slam_maps.png) | 单回环和多帧共识的合图残差 |

每次探索的生成地图保存为 PGM/YAML 和 NPZ，SLAM 的局部图及合并图保存为 NPZ。Elements 盘 `unitree_go2/simulation/dual_robot_lab/` 下，`furnished-exploration-2026-12-01` 和 `furnished-slam-2026-12-01` 存放正式数据、逐次日志、PNG 和 SVG。`furnished-verification-2026-12-01` 保存本轮完整复跑，`furnished-comparison-2026-12-01` 保存增强和归档场景的对照图。[探索逐次结果](evidence/2026-12-01-furnished-lab/exploration_trials.csv) · [SLAM 逐次结果](evidence/2026-12-01-furnished-lab/slam_trials.csv)

## 复现

从仓库根目录运行，输出设为 Elements 盘中尚未使用的目录。如需重建历史场景对照，使用 `lab_sim.room_report`，并传入归档根下两批原始场景数据目录和正式增强房间数据目录。

```bash
python -m src.go2_exploration.lab_sim.run --room-profile src/go2_exploration/lab_sim/room_profile.json --out /path/to/room-exploration
python -m src.go2_exploration.lab_slam.run --room-profile src/go2_exploration/lab_sim/room_profile.json --out /path/to/room-slam
python -m src.go2_exploration.lab_sim.plots /path/to/room-exploration
python -m src.go2_exploration.lab_sim.replay /path/to/room-exploration
python -m src.go2_exploration.lab_slam.plots /path/to/room-slam
```

这是二维房间与传感器压力测试。底盘平移仍按栅格步进，台面和家具高度由雷达截面的平面几何简化，步态、接触、真实无线链路、不同反射材质的具体响应留待现场验证。
