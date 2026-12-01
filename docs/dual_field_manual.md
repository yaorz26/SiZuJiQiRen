# 双 Go2 双电脑现场手册（2026-12-01）

**第一次到场先做到：两狗不动，两台电脑都能看到同一张合图。** 随后可以由两名操作者分别遥控、继续共享建图。自主运动另有本机手动使能和实测停车验收。实验室中需要两台可独立运行 ROS 2 Humble 的电脑；只带 Windows 电脑时，先用原生 Ubuntu 机验单狗。第二台用 WSL2 必须单独通过以太网、DDS、持续收流和断链检查；进得去 SSH 不说明 WSL 能收到狗的数据。

**与仿真的区别：** 本版采用实测起点对齐、固定左右分区、两份局部 SLAM 地图、10 cm 公共栅格和低速栅格路线跟随。两只狗可以同时在各自区域内选择可达前沿。不做任意初始姿态自动配准，不跨分区抢任务，也不把仿真的回环或覆盖率算作真机结果。现场暂时没有独立可靠的环视观测时，可以用双遥控建图和路线预览。

## 1. 接线和安装（两台都做）

| A：r1 | B：r2 |
|---|---|
| 专用网口直连第一只狗；指定 A 的有线接口。运行本机 SLAM、r1 节点、公共地图服务。 | 另一条网线直连第二只狗。运行本机 SLAM、r2 节点，通过 Wi-Fi 的 SSH 隧道访问 A。 |
| 左边场地、一只确认配对的手柄、一名操作者。 | 右边场地、另一只已验证的手柄、另一名操作者。 |

两条狗侧网线各自独立，允许两边的狗使用同一出厂地址。不要把两条狗侧网线插进同一交换机，不要桥接 Wi-Fi 和狗侧网口。两台机器各自在狗侧使用域 0；跨电脑仅传栅格和位置，服务只监听 `127.0.0.1:8765`。绑定网口依据[宇树官方 Ubuntu / ROS 2 配置](https://github.com/unitreerobotics/unitree_ros2#connect-to-unitree-robot)。

在两台 Ubuntu 22.04 的**新目录**分别执行，已有同学工作区照旧保留：

```bash
git clone --single-branch --branch codex/dual-go2-field \
  https://github.com/yaorz26/SiZuJiQiRen.git ~/go2_dual_field_ws
cd ~/go2_dual_field_ws
git rev-parse --short HEAD            # 两台应相同；更新已存在的此专用副本用 git pull --ff-only
source /opt/ros/humble/setup.bash
source ~/unitree_ros2/setup.sh        # 以实际已验证的宇树安装路径为准
ros2 pkg prefix unitree_go
ros2 pkg prefix unitree_api
```

安装缺少的 Humble 依赖（两台都需本机宇树消息包；没有则按上方官方文档编译），只构建本次用到的包。现场双机控制使用本仓库的分区跟随器，不需要启动 Nav2：

```bash
sudo apt-get install python3-colcon-common-extensions python3-scipy python3-yaml \
  ros-humble-rmw-cyclonedds-cpp ros-humble-slam-toolbox ros-humble-pointcloud-to-laserscan \
  ros-humble-tf2-ros-py ros-humble-nav2-map-server ros-humble-rosbag2-storage-default-plugins
colcon build --packages-select go2_tf_bridge go2_cloud_map_projector go2_slam_bringup go2_exploration \
  --cmake-args -DBUILD_TESTING=OFF
source install/setup.bash
```

## 2. 量场地、放两狗、设角色

选开阔无台阶的矩形区域，标出左下角原点、+x、+y、分界线和两处站位。以机身中心在地面的投影测 (x,y)；狗朝 +x 为 0°，朝 +y 为 +90°。在 A 复制[示例配置](../src/go2_exploration/config/dual_site.example.json)到自己的配置目录，填写实际长宽、分界 x、两只狗可辨认的资产编号/机身标签和站位角度。软件不会自动读取或认证序列号。两台用**同一份**现场文件。起点、机器朝向不能靠照片猜：

```bash
mkdir -p ~/.config/go2-dual
cp -n src/go2_exploration/config/dual_site.example.json ~/.config/go2-dual/site.json
# 编辑 A 的 site.json，再复制到 B 的 ~/.config/go2-dual/site.json
sha256sum ~/.config/go2-dual/site.json
ip -br -4 addr
```

`clearance_m` 是机身中心到边界至少保留的距离，要容纳**带载机身转动半径、停车前冲、地图对齐误差和额外余量**；示例 0.65 m 不是实测值。两侧为机器人和网线分别留出空间，不相互穿越。每次新开终端都加载下列环境，可自行保存为本机环境文件；两台的 `ROLE` 与 `DOG_IF` 按实际分别设置：

```bash
cd ~/go2_dual_field_ws
source /opt/ros/humble/setup.bash
source ~/unitree_ros2/setup.sh
source install/setup.bash
export ROLE=r1                          # B 写 r2
export DOG_IF=enp2s0                    # 换成本机接狗的有线接口
export SITE="$HOME/.config/go2-dual/site.json"
export MODE=preview
# 可选：安装并实测过独立水平安全观测雷达，存在到 base_link 的标定 TF 后再设置
# export CLEARANCE_SCAN=/clearance_lidar/scan
# export FLOOR_Z=-0.34                  # 机身坐标下测得的地板高度；示例来自旧数据
```

## 3. 第一轮：静止、无运动输出

每条持续运行的命令用单独终端。现场所有 ROS 命令使用 `bash scripts/dual_field.sh ros ...`，让 DDS 一直绑定正确的狗侧网口。

1. **A、B 各自**运行 `bash scripts/dual_field.sh doctor`。应依次收到本狗点云、里程计和递增的 LowState tick；超时先查网线、网口、Humble 环境。只打开一只狗也应能验证另一个 ROS 图没有收到它的话题。
2. 两狗安全停放时，两机各运行 `bash scripts/dual_field.sh handset`。一次只操作一只手柄；用不会触发行走的已知操作确认角色，只应在对应电脑出现输入。关手柄后应从有效包头变为无有效包头或无新帧，重新配对并回中后恢复；发布者只有一个。涉及运动或不认识的按键组合不要用来认狗。DL 灯常亮不能替代该检查。
3. **A** 起中心：`bash scripts/dual_field.sh hub --site "$SITE"`。要保存本轮结果，加 `--record` 并在开始前确认 A 上 `/media/yaorz/Elements` 已挂载、可写。**B** 转发到 A（替换账号和 Wi-Fi 地址，按实验室记录验证 SSH 主机指纹）：
   ```bash
   ssh -NT -o ExitOnForwardFailure=yes -o ServerAliveInterval=5 \
     -L 127.0.0.1:8765:127.0.0.1:8765 USER@A_WIFI_IP
   ```
   两侧 `bash scripts/dual_field.sh status` 应返回同一个 session；此时没有机器人条目正常。无需让 B 或狗访问公网端口。
4. 两台各开两个终端：`bash scripts/dual_field.sh slam` 和 `bash scripts/dual_field.sh agent`。**本轮不要启动 bridge**。站在量好的标记上保持静止；有本机 `/map` 和 `map → base_link` 后，在每台各执行一次：
   ```bash
   bash scripts/dual_field.sh ros service call /dual_field/anchor std_srvs/srv/Trigger '{}'
   bash scripts/dual_field.sh ros topic echo /dual_field/status --once
   ```
5. 两端 `anchored=true`、`team_ready=true`；中心状态有 r1、r2，seq 都在增长。用绑定在狗侧的 ROS 环境启动 RViz（`bash scripts/dual_field.sh ros run rviz2 rviz2`，如未装先装 `ros-humble-rviz2`）。Fixed Frame 选 `field`，加 Map `/dual_field/map`（Transient Local）及 Path `/dual_field/path`。也可用 `curl -f http://127.0.0.1:8765/map.pgm -o /tmp/dual-preview.pgm` 看最新合图。选两个彼此分开的已知箱角/墙角，分别从两侧观测，对照合图与卷尺；错位超出预留误差则重测站位、朝向与 TF。仅“合图有画面”不算对齐通过。
6. 两人可各自手动遥控，先一次一只、各走各的半区，观察地图是否随对应机器人移动而扩展；再停稳。试断开 B 的 SSH 隧道，A 应报未就绪且预览速度归零。无可达前沿或近场回波不足导致预览为零属于预期。停用隧道不会让操作员的独立手柄断联。`preview` 不发布真机速度，也不创建 Sport 请求发布者。

**重新定位：** 锚点只在本轮建立一次。换狗、搬离后重置里程计/SLAM、改配置、切换需要重启 agent 的模式，或遇到角色已占用/中心重启：先两边撤销运动，停旧 agent 与 hub，两只狗放回各自标记，建立新的 hub 会话并重新锚定。不要拿移动后的当前位置当原来站位。

## 4. 原始数据与收工

- A 的 hub 带 `--record`，开始时打印本轮目录；正常 **Ctrl+C** 后写 `site.json`、源码校验、双方最后状态，以及合图 `map.pgm/map.yaml`（两份地图都到过才有合图）。这是最后已知快照，可从状态里的 age 判断是否过时。
- 要保留原始点云、里程计、手柄、合图、路线、速度与停车请求，在每台**各自具有已验证外盘**时另开终端运行 `bash scripts/dual_field.sh record dual_box_01`。录制被动，正常 Ctrl+C 关闭。默认写 Elements 独立运行目录；没有第二块合适的存储时只在具备条件的一侧录制，明确另一侧缺少原始包。A 上的联合地图不能还原 B 的原始包。不要将含真机指令的话题从 rosbag 回放到狗侧 DDS。
- 在物理控制阶段先由操作者停车、撤销两边使能，确认静止，再按 agent、bridge、录制、SLAM、hub、SSH 的顺序收工。纸箱间距不能代替停车真值；记下手柄、地面、负载和试次。

## 5. 第二轮：有人现场启动的低速控制

`preview`、`probe`（一次最多 0.5 s 的低速命令）、`field`（本半区探索）是不同模式。切换按上面的重新定位流程。**先分别验收单只狗；另一只可锚定并保持预览。两只都通过，再分别允许自主。** 网线拖地时由各自的现场人员发起每次运动，有独立停车手段并照看线缆。没有经过实机验证的停车距离，不能直接从预览跳到双狗自主。近场检查按 30° 扇区汇总离地约 8 cm 以上的有效回波。扇区有回波并不代表扇区内每一点都无障碍，低矮物、地面落差和网线不能靠这项检查排除。

在本机填写本角色记录：`template` 只生成空表，所有检查默认未通过；`check` 只核对内容，不会使能或发运动指令。现场完成了哪项再填哪项，把测量和录制路径写到 `evidence_notes`。示例资产编号不能用于运动。

```bash
export MODE=probe PROBE_AXIS=crawl
export PERMIT="$HOME/.config/go2-dual/${ROLE}-${MODE}.json"
python3 scripts/dual_permit_record.py template "$SITE" "$ROLE" "$MODE" "$PERMIT"
# 核对本机/本狗/手柄、断开和恢复、独立停车、起点对齐后编辑本机记录
python3 scripts/dual_permit_record.py check "$SITE" "$ROLE" "$MODE" "$PERMIT"
```

按第 3 节重启到本轮，受测狗用相同环境分别启动 `agent` 和 `bridge`，二者必须使用相同站点、角色、模式和 probe 轴。bridge 初始未使能；另车仍需在线、锚定。先看 `/dual_field/status` 和净空、手柄是否回中。**以下两条只能由受测狗旁边的操作者在准备好之后，逐条手动执行。第二条才开始相应试验：**

```bash
bash scripts/dual_field.sh ros service call /guarded_velocity_bridge/arm std_srvs/srv/SetBool '{data: true}'
bash scripts/dual_field.sh ros service call /dual_field/enable std_srvs/srv/SetBool '{data: true}'
```

立即停止：优先使用已验证的独立手柄/停车手段。软件侧任何时候可在**每台本机**调用以下命令；网络超时或进程退出不能替代实测的独立停车手段。

```bash
bash scripts/dual_field.sh ros service call /guarded_velocity_bridge/arm std_srvs/srv/SetBool '{data: false}'
bash scripts/dual_field.sh ros service call /dual_field/enable std_srvs/srv/SetBool '{data: false}'
```

- 先做 `crawl`（至多 0.06 m/s 直行），再分别用 `PROBE_AXIS=forward`（至多 0.10 m/s）、`turn`（至多 0.25 rad/s 原地转）。改变轴要让 agent 与 bridge 一致，重启时回标记。probe 在桥和 agent 两端独立限时，不续发；0.5 s 限的是命令，不是机身完全停稳时间。原地转向必须有新鲜环视回波。测试停止请求、人工接管及断流，逐次记实际速度、最大前冲和响应，重连不能自行起步。
- `field` 用单独的现场记录。除四项静态核对，还要有至少三次现场停车/接管试次，实际覆盖 0.10 m/s 及 0.25 rad/s，填写机身转动半径、最差前冲和对齐误差余量。若短测未达到速度或验收不满足，保持 probe/preview。不能把录包里的手动松杆数据抄作真机程序停车数据。
- 双方各验收后，按上述步骤以 `MODE=field`、对应 field 记录重新启动和锚定，现场两人分别使能。只沿本机已观测空闲栅格规划；对方的障碍格优先。路线丢失、近场不清、地图/TF/对端过期、接管会停止本机运动。单轮 field 最长 90 s，无位姿进展超过 4 s 会撤销本机使能。手柄接管不等于另一只狗也停车；需要全场停车时两人分别停车。

## 实测限制和排障

| 看到什么 | 优先检查 |
|---|---|
| `doctor` 超时，或两台都看到同一只狗 | 一次只接一条狗侧网线；看 `DOG_IF`、以太网地址/载波、CycloneDDS 与宇树消息包。停止误接的节点后再测。 |
| hub 两分钟都是空的，或只见一个角色 | 静止锚定是否成功；B 的 8765 是否被其他进程占用；两端 `status` 的 session 是否相同；两份 site 是否完全一致。 |
| 地图重影，或断线后程序一直拒绝恢复 | 先对照站位朝向、共同参照物和各自实时 TF。hub/agent 换会话不能沿用旧控制授权；两人停好后重新锚定。 |
| 两图有了，路线为空 | 局部已知空闲带可能不足以容纳机身，或当前半区没有可达前沿。先遥控补扫或换开阔场地，别为了发出命令而缩小安全余量。 |
| 有路线但只能直行，转弯预览总是零 | 本机两个历史双箱包共 1,921 帧；以 `floor_z=-0.34 m, clearance=0.65 m` 离线核对，直行观测条件满足 905/995（行进）、863/926（静止），全周转向两组都是 **0 帧**。这测的是回波条件，不是可安全行走比例或实机制动性能。可继续遥控；若要自主转向，可加一台经标定、安装高度合适、持续提供有效回波的水平雷达并设 `CLEARANCE_SCAN`。旧建图 `/scan`、无穷远和未知方向均不能充当净空证据。即使有环视雷达，也必须在本场地通过验收。 |
| 运动门拒绝，或桥启不来 | 看 `permit check`、唯一速度源、手柄是否回中至少 0.5 s、是否单一 LowState/里程计来源，以及两终端角色、模式、轴与场地文件是否相同。中止试验时确保两台均停车。 |

可在宿舍独立复核：[Humble 双域联调测试](../src/go2_exploration/test/test_dual_ros_smoke.py)、[回环环境短测与手柄接管测试](../src/go2_exploration/test/test_dual_probe_ros.py)、[真实录包回波检查脚本](../scripts/check_dual_field_bag.py)（可选依赖 `rosbags`）。这些验证均未连接实验室机器狗。
