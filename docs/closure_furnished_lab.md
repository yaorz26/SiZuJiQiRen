# 增强房间与传感器扰动对照

在 9.60 × 7.20 m 的虚拟实验室中保留原有纸箱迷宫，加入带门洞的隔墙、贴墙柜、桌腿和一只倾斜纸箱。纸箱中心最多偏移 5.5 cm、朝向最多偏转 8°，模拟摆放误差。射线在连续平面几何上计算首次遮挡，建图仍以 0.15 m 栅格表达。[房间参数](../src/go2_exploration/lab_sim/room_profile.json) · [场景平面图](evidence/2026-12-01-furnished-lab/17_furnished_room_layout.png)

## 仿真条件

- **观测**。雷达逐束生成测距，随距离增加噪声。引入扫掠期间的位姿变化、随机距离偏差、斜入射漏测、机身遮挡扇区、少量近端虚假回波和两段短时扫描中断。移动推车在指定时间经过房间内部，协同探索中两台机器人也能遮挡彼此。有效无障碍回波与缺测分开编码，缺测束不清空地图。
- **运动**。自主探索使用有限转速、随机短暂停步和有记忆的定位扰动。规划和射线落图使用估计位姿，运动拦截由房间中的真实位置和几何判断。分布式 SLAM 使用两路独立采集轨迹，再按各自关键帧索引回放，加入轻微横摆、短时滑移和相关航向误差。两路回放索引用于协议对照，表示各自采集进度。
- **通信**。协同探索的双机地图快照另加随机丢失概率 7% 和 0–1.5 s 的离散传输延迟，迟到的旧快照会被丢弃。分布式 SLAM 沿用原来的点对点断链协议，以便比较房间和观测变化的影响。

扰动种类参考历史单机录制中的回传间隔、里程计漂移和短暂回波现象。配置量级是本轮压力测试假设，现场精确参数需要专项测量。[历史 Go2 记录](field_results_2026-11-18.md)

## 结果

用相同策略和 5 个配对随机种子新增 35 次协同探索、25 次分布式 SLAM。探索试次的缺测束约占 21%–22%，每次累计缺失 4–8 帧扫描（两机数据分别计帧）。覆盖率总时限仍为 108 s，估计轨迹、超时和失败都保留。

| 正常通信双机动态分配 | 原始纸箱场景 | 增强房间 |
| --- | ---: | ---: |
| 折线组达 90% 覆盖 | 5/5 | 4/5 |
| 折线组达标耗时中位数 | 34.8 s | 79.05 s |
| 分岔组达 90% 覆盖 | 5/5 | 5/5 |
| 分岔组达标耗时中位数 | 18.0 s | 36.0 s |
| 分岔组最终障碍 IoU 中位数 | 61.7% | 53.8% |

增强房间中 35 次探索有 32 次在时限内达标。折线路线单机组 2 次未达标，双机动态组 1 次未达标。耗时中位数仅用达标试次，覆盖曲线包含全部试次。覆盖率和 IoU 分别按两种布局各自的真值计算。房间几何、传感器和运动条件同时变化，本轮结果反映组合场景的差异。[探索对照表](evidence/2026-12-01-furnished-lab/exploration_comparison.csv)

分布式 SLAM 的共同重访组仍然 5/5 合图，相似通道中的多帧方案仍 5/5 拒绝合图。多帧组 R2 的位置误差中位数由原始场景的 0.339 m 升至 1.361 m。增强房间内，多帧组误差中位数略低于单回环的 1.467 m，但有两次误差更高，障碍 IoU 中位数也低于单回环组（7.3% 与 8.2%）。正确验收回环与获得准确的整张占据图需要分别考察。[SLAM 对照表](evidence/2026-12-01-furnished-lab/slam_comparison.csv)

## 结项图件和数据

| 图件 | 内容 |
| --- | --- |
| [17 房间布置](evidence/2026-12-01-furnished-lab/17_furnished_room_layout.png) | 原纸箱布局与连续墙体、纸箱、家具对比 |
| [18 雷达回波](evidence/2026-12-01-furnished-lab/18_lidar_noise_and_gaps.png) | 起步时、整帧缺失时、推车经过时的原始扫描 |
| [19 探索生成地图](evidence/2026-12-01-furnished-lab/19_furnished_occupancy_maps.png) | 静态房间真值、原始场景生成图与增强房间生成图 |
| [20 探索覆盖率](evidence/2026-12-01-furnished-lab/20_furnished_exploration_coverage.png) | 两种布置分别比较覆盖曲线和达标次数 |
| [21 SLAM 误差](evidence/2026-12-01-furnished-lab/21_furnished_slam_robustness.png) | 共同重访轨迹误差和相似通道误接收 |
| [22 SLAM 生成地图](evidence/2026-12-01-furnished-lab/22_furnished_slam_maps.png) | 单回环和多帧共识的合图残差 |

每次探索的生成地图保存为 PGM/YAML 和 NPZ，SLAM 的局部图及合并图保存为 NPZ。完整传感器、地图、轨迹和事件日志位于 Elements 盘 `unitree_go2/simulation/dual_robot_lab/` 下的 `furnished-exploration-2026-12-01` 与 `furnished-slam-2026-12-01`，对照文件的 SVG 在同级 `furnished-comparison-2026-12-01`。[探索逐次结果](evidence/2026-12-01-furnished-lab/exploration_trials.csv) · [SLAM 逐次结果](evidence/2026-12-01-furnished-lab/slam_trials.csv)

## 复现

从仓库根目录运行，输出设为 Elements 盘中尚未使用的目录。绘图入口还需要两批原始场景结果目录。

```bash
python -m src.go2_exploration.lab_sim.run --room-profile src/go2_exploration/lab_sim/room_profile.json --out /path/to/room-exploration
python -m src.go2_exploration.lab_slam.run --room-profile src/go2_exploration/lab_sim/room_profile.json --out /path/to/room-slam
python -m src.go2_exploration.lab_sim.room_report /path/to/clean-exploration /path/to/room-exploration /path/to/clean-slam /path/to/room-slam /path/to/comparison
```

这是二维房间与传感器压力测试。底盘平移仍按栅格步进，台面和家具高度由雷达截面的平面几何简化，步态、接触、真实无线链路、不同反射材质的具体响应留待现场验证。
