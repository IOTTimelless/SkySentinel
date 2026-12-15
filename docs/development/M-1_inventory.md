---
title: SkySentinel M-1 工程接管与环境盘点
summary: 基于现有工程、停止的容器和源码的只读调查，列出可复用链路、版本管理风险与分阶段开发建议。
generated_by: OpenAI Codex
date: 2026-12-14
status: in-review
tags: [robotics, ROS2, PX4, inventory]
---

## 结论与证据边界

SkySentinel 是现有 `/data/workspace/mid360-uav-sim` 工程上的增量项目。宿主工程根目录不是 Git 仓库；核心自研包和启动脚本不受 SkySentinel 的现有提交保护，而多个第三方仓库含未提交修改。**先保全并建立可追溯基线，再做迁移或业务开发**。容器已停止，以下运行链路均是源码与配置证据，不代表本次飞行或 ROS 图验证通过。设计书为目标架构而非已实现清单。

本次读取 SkySentinel 根 `AGENTS.md`、12 页设计书、启动脚本、源码、Git 状态、Docker inspect、停止容器的系统包数据库；未启动、重建、删除容器，未编译、安装或修改现有业务源码。Docker cp 仅读取容器系统版本和包数据库到 `/tmp`；未执行任务、飞行和功能测试。

## 真实目录与归属

```text
/data/workspace/
├── SkySentinel/                   # 独立 Git 仓库；设计书和规范
│   ├── AGENTS.md  README.md  CHANGELOG.md  .gitignore（未跟踪）
│   ├── docs/                      # 项目设计书
│   └── drone_ws/                  # 空目录，不是现有工作空间
└── mid360-uav-sim/                # 工程集合，根目录没有 .git
    ├── docker/                    # Dockerfile / compose / entrypoint / start.sh
    ├── drone_ws/                  # 实际任务与算法工作空间
    │   ├── src/{my_mission,lio_px4_bridge,layered_map_planner,
    │   │        octomap_height_layer_server,FAST_LIO,FUEL,px4_msgs}/
    │   ├── {build,install,log,photos,config,scripts}/
    │   ├── start_mode_a_stack.sh  start_mode_b_stack_to_offboard.sh
    │   ├── mode_b_startup_gate.py  cylinder_check.world  nav2_mode_b.yaml
    │   └── src/{build,install,log}/ # 源码目录内也有构建残留
    ├── PX4-Autopilot/             # PX4 与 gazebo-classic 子模块
    ├── mid360_gazebo11_ws/        # Livox Gazebo 插件
    ├── livox_ws/  Livox-SDK2/    # 驱动与 SDK
    ├── gazebo_enway{,_install}/  sdformat9{,_install}/
    ├── Micro-XRCE-DDS-Agent-v2.4.2/  third_party/nlopt-2.7.1/
    ├── UAV_ENV_RECORD/  logs/  docker/
    └── UAV Simulation.tar.xz      # 原有大归档，不改动
```

上图是按职责归纳的目录结构，不逐项展开 PX4、Gazebo 和第三方源码。`drone_ws/src/my_mission`、`lio_px4_bridge`、`layered_map_planner`、`octomap_height_layer_server` 本身无独立 `.git`，也不在父仓库下；这些文件当前没有 Git 基线。

## Git 仓库与工作区现状

SkySentinel 根 `/data/workspace/SkySentinel` 为 `main`，HEAD `478f69c`（`docs: initialize SkySentinel project specification`），远端 `git@github.com:IOTTimelless/SkySentinel.git`；`.gitignore` 未跟踪，尚未提交。它没有包含宿主工程代码。下面 HEAD 为现场采样，分支为空表示 detached HEAD；状态仅代表本次检查时的 Git 结果。

| 相对宿主工程路径 | 分支 / HEAD | 远端来源 | 当前状态摘要 |
|---|---|---|---|
| `PX4-Autopilot` | detached `1dacb4cdef`，标签 v1.14.3 | PX4/PX4-Autopilot | 2 修改、48 删除、2 子模块脏状态、1 未跟踪；包含定制 airframe，删除项需逐项核对 |
| `PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic` | detached `2e3ed9b` | PX4/PX4-SITL_gazebo-classic | `.gitignore` 修改，`models/iris_mid360/` 未跟踪 |
| `drone_ws/src/FAST_LIO` | `ros2` / `2fffc57` | Ericsii/FAST_LIO_ROS2 | `config/mid360.yaml`、`src/laserMapping.cpp` 修改 |
| `drone_ws/src/FUEL` | `main` / `64384d9` | SheepYang666/FUEL-ROS2 | 14 个跟踪文件修改，Mode A launch 未跟踪；包括地图、frontier、规划与轨迹 |
| `drone_ws/src/px4_msgs` | detached `ffb6e80` | PX4/px4_msgs | clean |
| `mid360_gazebo11_ws/src/livox_laser_simulation` | `master` / `1baa3bd` | Gitee SMBU-POLARBEAR/livox_laser_simulation | 插件头、实现和 xacro 三处修改 |
| `livox_ws/src/livox_ros_driver2` | detached `2144554` | Livox-SDK/livox_ros_driver2 | clean |
| `Livox-SDK2` | detached `c0796f0` | Livox-SDK/Livox-SDK2 | `install/` 未跟踪 |
| `gazebo_enway` | detached `dd974c32d2` | enwaytech/gazebo | clean |
| `sdformat9` | detached `9ee2d4f3` | gazebosim/sdformat | clean |
| `third_party/nlopt-2.7.1` | detached `09b3c2a` | stevengj/nlopt | `install/` 未跟踪 |
| `Micro-XRCE-DDS-Agent-v2.4.2` | 无法解析 | 无法读取 | `.git` 指向旧机器 `/home/zguav/.../worktrees/...`，Git 元数据不可用；源码与安装产物仍在 |

嵌套仓库还包括 PX4 的 `mavlink`、`pymavlink`、`Micro-XRCE-DDS-Client`、`gps/devices`、`libevents`、`nlohmann_json`、`OpticalFlow`、`klt_feature_tracker`、`jMAVSim`、`jMAVlib`，以及 FAST-LIO 的 `include/ikd-Tree`。其中 `jMAVSim` 因其子仓库 `jMAVlib` 含删除文件而显示脏状态；其余以上列出的深层源码仓库为 clean。构建目录中另有自动下载的嵌套 Git 副本，不等同项目源码基线。完整远端与状态可在各目录执行 `git --no-optional-locks status --short` 和 `git remote -v` 查询。不可在核对前 reset、clean、重建或覆盖。

## Docker 和环境

| 项目 | 检查结果 |
|---|---|
| 容器 | `mid360-uav-sim`：exited，退出码 **137**，`OOMKilled=false`；无法据此认定退出原因 |
| 名称与镜像 | 容器配置名 `mid360-uav-sim:humble-jammy`，实际镜像 ID `sha256:922c8b88...`；当前同名 tag 指向 `sha256:6d761b36...`，旧 ID 的镜像 inspect 不可用，故不可假定可复现相同容器 |
| 容器文件系统 | 读取 `/usr/lib/os-release` 得 Ubuntu **22.04.5**；dpkg 数据库显示 ROS Humble desktop、Nav2 `1.1.20`、octomap-server `2.3.1`、Fast DDS RMW `6.2.10`、libgazebo11 `11.10.2` 已登记安装；不是运行验证 |
| 启动配置 | Dockerfile、`docker/compose.yaml`、`docker/compose.gpu.yaml`；容器以用户 `sim`、工作目录 `/workspace/mid360-uav-sim`、entrypoint `/usr/local/bin/mid360-entrypoint`、命令 `bash`；host 网络与 IPC，GPU 请求 all，DISPLAY `:1`，ROS_DOMAIN_ID `0` |
| 映射 | 宿主 `/data/workspace/mid360-uav-sim` ↔ 容器 `/workspace/mid360-uav-sim`（rw）；`/tmp/.X11-unix` 同路径绑定。故宿主 `drone_ws/src` ↔ 容器 `/workspace/mid360-uav-sim/drone_ws/src` |
| 快捷路径 | entrypoint 对存在的项目目录在 `/home/sim` 建立链接；这属于脚本设计，当前停止状态未核验所有链接有效性 |
| 源码及构建 | `PX4-Autopilot` 的 `git describe` 为 v1.14.3；PX4 SITL、MicroXRCEAgent 二进制和三个工作空间 `install/setup.bash` 存在，但无法证明当前镜像中可运行。Agent 源目录标注 2.4.2，不等于运行时版本验证 |
| Gazebo | dpkg 有 libgazebo11，入口优先项目本地 `gazebo_enway_install`；实际执行时加载的二进制与库版本仍待启动后验证 |

**注意** `docker/start.sh` 使用 `docker compose up -d --build`，可能构建并重建容器；`stop` 使用 `compose down`。Mode A 启动脚本含进程清理，Mode B 宿主侧信号清理也包含 `pkill`；这些脚本均不适合直接当作本次只读检查命令。

## 现有架构与关键接口

### 公共链路

`iris_mid360` Gazebo 插件 → `/livox/lidar`、`/livox/imu` → FAST-LIO → `/Odometry`、`/cloud_registered`、`/cloud_registered_body`；`lio_px4_bridge` 接 `/Odometry` 与 PX4 同步信息后发布视觉里程计给 PX4。FAST-LIO 的 `laserMapping.cpp:639` 将里程计 frame 定为 `camera_init`、child 为 `body`，在 `:657` 构造 TF；`config/mid360.yaml:13` 定义 LiDAR 输入。定位转接见 `lio_px4_bridge/lio_px4_bridge/lio_px4_bridge.py:96` 的 `LioPx4Bridge` 与 `:144` 的 `odom_callback`。

Mode B 启动脚本定义 `body → mid360_s1_sensor` 静态 TF 平移 z=0.14 m；Mode A 还额外发布单位 `camera_init → world` 静态 TF。这是启动配置而非已证明真实外参；新世界原点改变时必须实测整个变换和时间戳。

### Mode A：探索

实际启动入口 `drone_ws/start_mode_a_stack.sh:264` 起依次包含 Agent、Gazebo、PX4、模型、FAST-LIO、定位桥、TF、`fuel_input_bridge`、waypoint generator、`traj_server`、FUEL、位置转接及任务状态机；默认不自动调用任务服务。数据链：`/Odometry` → `FuelInputBridge.odom_callback`（`my_mission/fuel_input_bridge.py:47`）→ `/fuel/map_pose`；`/cloud_registered` 和里程计进入 FUEL `exploration_node`（`FUEL/fuel_planner/exploration_manager/launch/algorithm_mode_a.launch.py`），`FastExplorationManager::planExploreMotion`（`.../src/fast_exploration_manager.cpp:88`）搜索 frontier、生成轨迹；`FastExplorationFSM` 发布 `/planning/bspline`（`.../fast_exploration_fsm.cpp:49`）；`traj_server.cpp:232` 接轨迹，输出重映射到 `/planning/pos_cmd`；`FuelPosCmdToPx4.timer_callback`（`my_mission/fuel_pos_cmd_to_px4.py:100`）发 PX4 控制模式和轨迹设定。

`ModeAOffboardMission`（`my_mission/mode_a_offboard_mission.py:49`）提供 `std_srvs/Trigger` 的 `/mode_a/start_mission` 和 `/mode_a/land`（`:108`），通过 enable 与 override 管理 Mode A 桥，并调用 `/camera/capture`。脚本中的探索地图和边界是约 20×20×6 m（`start_mode_a_stack.sh` 的 launch 参数），不能覆盖 40×28 m 新世界而无需重新评估。

### Mode B：巡检导航

`drone_ws/start_mode_b_stack_to_offboard.sh:285` 描述并实现分阶段门禁：Agent → Gazebo → 静态 TF → PX4 → Spawn → clock/点云 → FAST-LIO/TF → bridge → OctoMap → 六层 → A* → APF → replan → 拍照 → Offboard；未自动发布目标或调用起飞服务。`mode_b_startup_gate.py` 是启动期间检查，不能代替持续运行期验收。脚本中的 watchdog 是可选项，缺失时继续；本次检查 `drone_ws/tools/mode_b_map_watchdog.py` 不存在。

OctoMap 节点使用 `cloud_in:=/cloud_registered_body`、`frame_id:=camera_init`、分辨率 0.1 m、最大量程 5 m；`OctomapHeightLayerServer`（`octomap_height_layer_server/src/octomap_height_layer_server.cpp:17`）从 `/octomap_full` 与 `/projected_map` 发布六个 `/height_layers/z_*`，使用 reliable / transient-local QoS，垂直安全半宽默认 0.20 m（`:29`）。

`LayeredGlobalPlanner.plan_goal`（`my_mission/layered_global_planner.py:157`）接受 `geometry_msgs/PoseStamped` `/mode_b/goal`，默认要求 `camera_init`，消费六层和 `/Odometry`，产生 `nav_msgs/Path` `/layered_path`、`/mode_b/global_path`；缺图、旧图、frame 不匹配会发布空路径。`LocalCostVolumeAPF`（`my_mission/local_cost_volume_apf.py:38`）使用点云、路径和里程计，输出 `/mode_b/velocity`、`/mode_b/velocity_valid` 和 `/mode_b/replan_request`；`GlobalReplanManager.request_cb`（`my_mission/global_replan_manager.py:80`）缓存并重发目标。该管理器由脚本直接以 `python3` 启动，不在 `my_mission/setup.py` 的 console scripts 中。

`LayeredPathOffboard`（`my_mission/layered_path_offboard.py:49`）消费路径和 APF 速度，提供 `std_srvs/Trigger` `/mode_b/start_mission`（`:149`），发 `/fmu/in/offboard_control_mode`、`/fmu/in/trajectory_setpoint`、`/fmu/in/vehicle_command`，PX4 QoS 为 BEST_EFFORT / KEEP_LAST 1；实现中含预检查、起飞、到点悬停、拍照重试和降落状态逻辑，是否已形成所需完整多目标闭环需运行核验。它将 `camera_init` 当 ENU 的假设写在文件开头，不能由此推断它与 Gazebo world 必然重合。

`CameraCaptureNode.capture_cb`（`my_mission/camera_capture_node.py:45`）订阅 `/drone/camera/image_raw`，通过 `std_srvs/Trigger` `/camera/capture` 保存新鲜 JPEG 并在响应 message 返回路径；接口没有目标 ID 等请求字段。该节点本身未保存设计书要求的全套关联元数据。`layered_map_planner/src/layered_map_node.cpp:7` 是只警告、不发布路径的安全占位；其注释所述 Nav2 路径与当前 Python 3D A* 实现存在陈旧描述，不能当作实际调用链。

上述节点函数路径均相对于 `/data/workspace/mid360-uav-sim/drone_ws/src/`；脚本路径相对于 `/data/workspace/mid360-uav-sim/`。坐标、话题方向及 QoS 来源为源代码静态检查，尚无实际 ROS 图、实测频率、消息时间戳与 frame 验证。

## 可复用、需修改、需新增

| 分类 | 内容 | 接管建议 |
|---|---|---|
| 候选复用 | Mid-360 插件、FAST-LIO、定位桥、PX4 SITL、Agent、现有两个模式的规划与控制、六层投影、拍照服务 | 保留现有源码和局部修改；先运行基线验收，再确认可复用程度 |
| 需评估修改 | Mode A 探索边界与记录；Mode B 目标接入、完成事件与任务生命周期；相机图像元数据；世界/局部 frame 映射；启动和互斥保护 | 保持现有接口，逐项检查状态所有权、失效与兼容性；是否实际改动由后续单项任务决定 |
| 建议新增 | 模式所有权和任务调度、目标清单、记录/结果管理、探索记录、视觉分析及其评估接口、新世界资源 | 先定义契约并复用已有服务；具体拆包待接管基线确认，避免提前重复实现 |
| 需单独设计 | Mode A 地图转 Mode B、任务恢复、观测目标的可达性/外参与安全膨胀 | 当前未发现足够证据证明已有端到端能力；不能把缺少证据等同断言仓库完全不存在 |

## 主要风险

1. **源码资产未纳入 SkySentinel**：新仓库的空 `drone_ws` 不是容器挂载目录；只在新仓库开发不会自动影响现有运行工程。没有做复制、迁移或替换。
2. **既存修改与删除**：PX4 多处删除、FUEL/FAST-LIO/插件修改、Git worktree 链接失效，直接换仓、重置或仅记录上游 commit 均可能丢失实际运行版本。需要用户审查并选定接管快照策略，不能盲目作为上游提交。
3. **Offboard 竞争**：A 桥与 B 控制器都发布相同 PX4 输入话题；各自状态机不等于跨模式全局仲裁。运行时需验证单一发布者、切换前停发及超时降级。
4. **坐标与时间**：Mode A 静态 `camera_init→world` 单位变换是运行假设；目标坐标、相机 optical frame、NED/ENU、传感器时间和仿真时钟需单独测量。六层采样并非飞行指令。
5. **启动与环境可复现性**：容器停止，旧容器镜像 ID 与当前 tag 不同；启动脚本可能杀进程或通过 compose build 改变容器，不可直接执行作为无副作用检查。出口 137 的原因未确定。
6. **功能边界**：已有单目标控制、拍照和 CSV 线索不等同目标队列、完整任务归档、返航、地图交接或 AI 已验收。外参、观察位姿、碰撞安全均未现场验证。

## 开发计划（按 Feature Plan 模板裁剪）

### 1. 开发背景

基于已基本跑通的现有 Mode A/B，先接管资产与环境，确保后续工作可以复现与回滚，再按设计书分阶段增量实施。

### 2. 开发目标与非目标

目标：建立源码来源及修改的可追踪基线；验证既有两模式与依赖；明确定义源代码与 SkySentinel 仓库的关系；之后实现工业巡检能力。当前 M-1 不写业务代码、不启动 M0、不修改现有工程或重建容器。

### 3. 输入和输出

输入为现有工程、容器配置、已验证的系统接口及设计书；输出为经用户审查的资产清单、版本策略、基线测试结果和分项实施计划。地图、目标和任务接口需在后续设计中指定类型、坐标、QoS、时间和所有权。

### 4. 实现方案与 5. 修改范围

| 步骤 | 范围与目的 | 验收或决策点 |
|---|---|---|
| M-1a 资产保全 | 审阅所有未提交差异、删除文件和无 Git 自研包；记录上游 commit、diff、未跟踪文件及许可证 | 可还原每份源码的版本和本机改动；备份/迁移方式须事先与用户确认 |
| M-1b 仓库边界 | 决定将自研包引入 SkySentinel，或使用分仓/固定引用；第三方定制以明确的独立仓库、补丁或可追溯来源管理 | 明确容器实际挂载路径、构建入口及每个仓库的所有者；保留现场原件 |
| M-1c 环境基线 | 审查现有容器/镜像差异后，用户审查运行方式；仅在运行条件允许时核验 ROS、PX4、Gazebo、Agent、插件和库 | 版本、构建、QoS、TF、clock、点云和日志均有证据；禁止并发两模式 |
| M-1d 单模式验收 | 分别验证 Mode A、Mode B 的既有轨迹、任务启动/停止、重规划、悬停、拍照和失败处理 | 单模式可重复、记录实际命令和结果；明确现有可用功能边界 |
| M0（等待批准） | 场景设计与资源包 | 世界可加载、净空、碰撞、坐标和顶棚切换验证；不在本任务实施 |
| M1–M5 | 依次公共底座、探索记录、Mode B 多目标、任务管理、视觉和评估 | 每步先确认接口与安全状态，按小任务测试和提交；设计书编号与本次 M-1 独立 |

### 6. 风险与异常

容器不可用先确认镜像及退出原因；任务超时、数据过期、TF 不可用、路径为空、相机失败、模式切换失败必须在后续设计逐项规定安全动作。地图不可交换时建立独立转换和一致性验证，不假设格式可通用。

### 7. 验证计划

先静态检查和构建结果审阅，再做各模块 ROS topic/service/type/QoS/frame/时间戳检查；分开验证两个模式的正常、空数据、超时、目标非法、APF 丢失、拍照失败、中止与单控制源。完整 SITL、GPU/GUI 与性能在具备运行条件时实施，所有未执行项目标记未运行。

### 8. AI Coding Plan 与 Git 分支建议

推荐 `main` 保持审查通过的可复现基线；按单任务从确认的基线创建 `docs/m-1-baseline`、`feature/<scope>` 或 `fix/<scope>`，每项一个聚焦提交；第三方仓库保持独立远端和记录准确 commit/补丁，不将嵌套 `.git` 当普通文件直接提交。先盘点 `.gitignore` 与大文件、构建/日志/图片归属，确认迁移来源和归档方法，再决定 submodule、vendor 或补丁策略。分支、迁移、第三方提交、标签及远端推送均不在本次执行；里程碑标签待验收并经用户确认。

## 未运行与待确认

未运行：ROS 2 节点/服务/topic、PX4 SITL、Gazebo GUI、任一模式飞行、构建/colcon 测试、帧率/传感器真实性、摄像与地图保存端到端。待用户审查后确定：现有工程代码如何纳入 SkySentinel、如何保存所有脏改动、何时检查或启动现有容器、是否为新工程配置持久挂载及基线验收场景。当前报告是静态盘点，不作为飞行安全验证结论。
