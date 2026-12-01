# Unitree Go2 ROS 2 工作区

面向 Ubuntu / ROS 2 Humble 的 Go2 实验工作区，包含状态记录、点云处理、
TF 桥接、SLAM 启动配置和现场数据采集脚本。

结项主线为[增强房间双机二维协同探索与分布式 SLAM](docs/closure_sparse_lidar.md)。
报告汇总增强房间的 35 次探索与 25 次 SLAM 仿真，含图件、结果表和复现入口。
原始理想场景和上一版 SLAM 对照见[历史基线归档](docs/archive/2026-12-01-ideal-baselines/README.md)。

项目计划只维护 [docs/PLAN.md](docs/PLAN.md)；历史计划与指导见
[归档目录](docs/archive/README.md)，不再作为行动依据。

双 Go2 实机联调请从[双狗双电脑现场手册](docs/dual_field_manual.md)进入：先静止合图，再分别验收停车和低速分区探索。

## 获取代码

```bash
git clone --recurse-submodules git@github.com:yaorz26/SiZuJiQiRen.git
cd SiZuJiQiRen
```

已有工作区需要初始化固定版本的 KISS-ICP：

```bash
git submodule update --init --recursive
```

`src/kiss-icp` 来自上游 PRBonn/KISS-ICP，父仓库固定在提交
`1ffa7d7512f10bfc8b1185095011fa31184019e3`。本地依赖来源和使用方式见
[vendor/README.md](vendor/README.md)。

## 主要内容

| 路径 | 用途 |
|---|---|
| `src/go2_tf_bridge` | 里程计与 TF 桥接 |
| `src/go2_lidar_snapshot`、`src/go2_lidar_filter` | 点云保存和过滤 |
| `src/go2_state_logger` | 机器人状态记录 |
| `src/go2_slam_bringup` | 时钟对齐、运动补偿扫描与二维 SLAM 启动配置 |
| `src/go2_exploration` | 单狗前沿探索仿真、目标预览和手柄接管验证 |
| `src/go2_exploration/lab_sim` | 实验室纸箱迷宫双机二维仿真、批量评估与结项出图 |
| `src/go2_exploration/lab_slam` | 双节点局部建图、邻域回环确认、点对点位姿优化和实验评估 |
| `src/go2_cloud_map_projector` | 将三维点云投影为二维占据栅格 |
| `src/go2_kiss_icp_bringup` | Go2 KISS-ICP 里程计与地图投影配置（候选路线） |
| `scripts/` | 现场录制、连续性观察、回放、地图保存与质量评估 |

## 构建与运行

需安装 ROS 2 Humble、colcon、相应 ROS 消息/启动依赖及 Eigen3、TBB。
运动和状态接口包还依赖本机已安装的 Unitree ROS 2 消息与 API；先加载
当前已经验证可用的 Go2 环境。

建图包的启动方式、输入话题和当前限制见
[go2_slam_bringup README](src/go2_slam_bringup/README.md)。首次构建后加载
`install/setup.bash`。构建产物会在本地生成，由 Git 忽略。

KISS-ICP 是候选里程计路线，其构建与运行说明已归档：
[KISS_ICP_NEXT_STEPS.md](docs/archive/2026-10-10/KISS_ICP_NEXT_STEPS.md)。

## 计划、记录与数据管理

- [项目计划（唯一计划）](docs/PLAN.md)
- [原始需求](docs/requirement.md)
- [2026-10-10 实机测试记录](docs/stationary_test_2026-10-10.md)
- [2026-10-10 SLAM 状态与质量限制](docs/slam_status_2026-10-10.md)
- [2026-10-10 数据索引](docs/data_index_2026-10-10.yaml)
- [2026-10-24 离线分析](docs/offline_analysis_2026-10-24.md)
- [2026-10-25 实验结果与限制](docs/field_results_2026-10-25.md)
- [2026-10-25 数据索引](docs/data_index_2026-10-25.yaml)
- [数据提交与备份约定](docs/data_publication.md)
- [2026-11-18 实验记录：移动建图、双箱和停车](docs/field_results_2026-11-18.md) · [本机数据与校验清单](docs/data_inventory_2026-11-18.csv)
- [2026-11-17 外盘数据清单与 SHA-256](docs/data_inventory_2026-11-17.csv)
- [随仓库保存的小型证据](docs/evidence/README.md)
- [历史计划与指导（归档）](docs/archive/README.md)

录制、点云、地图、视频和大规模实验数据优先保存到
`/media/yaorz/Elements/unitree_go2`。默认采集入口检查外盘挂载、可用空间
和写入条件，失败时停止。每次运行独立保存元数据和配置快照。
源码、配置、脚本、文档及小型数据索引保留在工作区。
GitHub 同步结论、关键报告、配置快照和校验索引；原始录制、大型点云与
派生数据保留在外盘。本次不将整盘数据打包为 ZIP，也不把 GitHub 仓库
视作原始实验数据的备份。具体范围见[数据提交约定](docs/data_publication.md)。
