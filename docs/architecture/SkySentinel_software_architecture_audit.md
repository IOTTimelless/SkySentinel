# SkySentinel 软件工程架构审计与产品化改造蓝图

> **历史阶段文档**：本文记录 Phase 1 前期的架构审计与改造蓝图；当前总体架构唯一入口见 [`overview.md`](overview.md)。

- **审计基准时间**：2026-12-16
- **审计基准 Commit**：`f0ac645`（分支 `main`，与 `origin/main` 同步，工作区干净）
- **工程路径**：宿主机 `/data/workspace/SkySentinel`（容器内 `/workspace/SkySentinel`）
- **Underlay 路径**：宿主机 `/data/workspace/mid360-uav-sim`（容器内 `/workspace/mid360-uav-sim`，保持只读）
- **开发容器**：`skysentinel-dev`（审计时处于 `Exited (137)` 状态，本次为纯只读静态源码审计，未启动仿真或修改代码）
- **审计范围**：全量 `drone_ws/src/`（4 个 ROS 2 Package）、`scripts/`（61 个代码文件 + 5 个配置文件）、`config/`、`tests/`、`docs/validation/` 与 Underlay `mid360-uav-sim/drone_ws/src/` 复用接口。

---

## 一、核心结论摘要

1. **当前架构的真实画像**：SkySentinel 已完成 M0.1–M0.6.3、M1、M2/M2-R1/M2-Final 与 M3 的阶段验证，**算法链路验证扎实、安全隔离与验收证据严谨**，但**软件工程形态严重滞后于算法进展**。
2. **代码结构失衡（量化事实）**：
   - `drone_ws/src/` 仅有 **4 个 ROS 2 Package（30 个代码文件，5,791 行）**，其中真正承担长期运行时业务能力的 ROS 2 节点只有 2 个（`motion_test_node` 与 `exploration_supervisor`）外加 1 个 Gazebo 插件（`sky_sentinel_gt_plugin`）；其余包含资源生成脚本、测试与纯验证用的运动学假定位驱动（`gazebo_kinematic_driver`）。
   - `scripts/` 目录却承载了 **61 个代码文件、6,013 行代码**（超过正式 ROS 2 Package 总行数），其中 **19 个纯业务逻辑文件（2,452 行，40.8%）+ 2 个业务/实验混合文件（361 行）**实质承担了整个 M0.5 定位桥接/锚定、M0.6 公共数学与预检库、**全部 M2 地图交接/规划/避障**以及**全部 M3 任务闭环编排**。
3. **当前最大的三大架构病灶**：
   - **病灶一：业务代码与脚本倒挂，ROS 2 包反向依赖 `scripts/`**。`sky_sentinel_motion_test` 在导入阶段通过 `sys.path.insert` 反向导入 `scripts/m061r1`、`scripts/m061r2` 与 `scripts/m063_instance`；M2 与 M3 甚至完全没有对应的 ROS 2 Package。
   - **病灶二：系统分裂为两套互不相通的“双轨运行栈”**。M0.5/M0.6.3 跑在 `PX4 SITL + FAST-LIO2 + sky_sentinel_motion_test` 轨道（由 `scripts/m063_run.py` 在外部接管状态机），而 M1/M2/M3 跑在 `GazeboKinematicDriver + /set_entity_state` 假定位瞬移轨道；两者之间**没有任何代码导入、Topic/Service 通信或控制交接**。
   - **病灶三：配置与实现双轨漂移、Underlay 复用停留在进程内 Monkey-Patch**。`config/motion_test_default.yaml` 与 `config/mode_a_tunnel.yaml` 均为未被任何 launch 加载的死配置且参数已漂移；M2/M3 对 Underlay `LayeredGlobalPlanner` 和 `LocalCostVolumeAPF` 的复用是通过进程内实例化 + 替换发布器伪对象完成的，尚未封装为标准的 ROS 2 服务/节点边界。
4. **关于 M4 的明确决策判断**：
   - **不应直接进入 M4 工业设备感知开发，必须先完成第一阶段（核心业务代码归位与架构规范化）**。原因很现实：M4 的视觉感知与 M5/M6 的多目标巡检强依赖统一的地图管理、导航接口、任务编排与定位/运动底座；如果在当前 `scripts/m3/run.py`（继承 `scripts/m2final/trial.py`）和反向依赖 `scripts/` 的底座上继续堆叠 M4，只会制造更多一次性脚本和更深的债务，最终彻底滑向“Python 脚本拼装的仿真 Demo”。

---

## 二、项目环境与代码规模摸底

### 2.1 仓库与目录量化统计

| 目录 | 代码文件数（`.py/.cpp/.sh`） | 代码行数 | 配置文件数（`.yaml/.json/.rviz/.world`） | 实际定位 |
|---|---:|---:|---:|---|
| `drone_ws/src/sky_sentinel_world` | 9 | 665 | 3 | 仿真世界资源、离线资产生成器与静态测试 |
| `drone_ws/src/sky_sentinel_gt_plugin` | 1 | 208 | 0 | Gazebo Classic C++ WorldPlugin（真值发布） |
| `drone_ws/src/sky_sentinel_motion_test` | 12 | 3,417 | 3 | M0.6.2/M0.6.3 运动控制、安全守卫与状态机 |
| `drone_ws/src/sky_sentinel_exploration` | 8 | 1,501 | 1 | M1 Mode A 探索监督器与运动学验证驱动 |
| **`drone_ws/src/` 小计** | **30** | **5,791** | **7** | **Overlay ROS 2 工作空间** |
| `scripts/`（根目录） | 26 | 2,244 | 0 | M0.5/M0.6.x/M1 启动、桥接、锚定、实验与故障注入 |
| `scripts/m061r1/` | 6 | 256 | 0 | M0.6.1-R1 几何库（C 类）与早期采集/原型（D 类） |
| `scripts/m061r2/` | 5 | 1,150 | 0 | 坐标变换、时间对齐、PX4 预检（C 类）与静态分析（B 类） |
| `scripts/m2/` | 8 | 601 | 1 | M2 地图快照、体素/EDT、规划器适配、回放与场景验证 |
| `scripts/m2r1/` | 8 | 605 | 1 | M2-R1 常驻规划 Worker、局部狗腿恢复、几何/APF 评估 |
| `scripts/m2final/` | 3 | 598 | 1 | M2-Final 运动学闭环执行器 `Trial`、录屏与评分 |
| `scripts/m3/` | 5 | 559 | 2 | M3 探索→导航闭环编排 `Mission`、走廊障碍监测、RViz 视图 |
| **`scripts/` 小计** | **61** | **6,013** | **5** | **混杂了工程脚本、实验工具与核心业务逻辑** |
| `tests/` | 20 | 1,668 | 0 | M0.5–M3 单元测试与集成测试（`unittest`） |
| `config/` | 0 | 0 | 6 | M0.5/M0.6.x 共享配置（FAST-LIO 参数、PX4 策略等） |

---

## 三、ROS 2 Package 深度审计（`drone_ws/src/`）

### 3.1 总览矩阵

| Package | 构建类型 | 真正 ROS 2 Node / Plugin | 独立构建/启动 | 核心职责 | 主要工程缺陷 |
|---|---|---|---|---|---|
| `sky_sentinel_world` | `ament_cmake` | 无（仅资源 + 离线脚本） | 可独立构建；无标准 launch | 工业管廊 SDF 世界与 6 类设备模型生成/状态切换 | `.world` 不含设备与 GT 插件，依赖外部脚本拼装；`test/` 未接入 `colcon test` |
| `sky_sentinel_gt_plugin` | `ament_cmake` | `GroundTruthPlugin`（Gazebo WorldPlugin，内置 `rclcpp::Node`） | 可独立构建 `.so`；无独立 launch | 50 Hz 仿真时间发布模型/IMU/LiDAR 真值位姿 | 缺失 `gazebo_dev` 依赖声明；模型重载后指针不重查；内部节点无 executor spin |
| `sky_sentinel_motion_test` | `ament_python` | `motion_test_node`（`MotionTestNode`） | **无法脱离源码仓独立运行** | 受控运动状态机、PX4 适配、健康监测、安全守卫、遥测与 RViz 可视化 | **反向 `sys.path` 依赖 `scripts/`**；`MotionTestNode` 自身空转，`SITL_CONTROL` 被 `m063_run.py` 外部接管；`motion_test_default.yaml` 为死配置 |
| `sky_sentinel_exploration` | `ament_python` | `exploration_supervisor`、`gazebo_kinematic_driver` | 依赖 Underlay 与外部仿真进程 | Mode A 探索监督/覆盖率/终止策略 + 无 PX4 运动学驱动 | 业务节点与纯验证假定位驱动混包；`mode_a_tunnel.yaml` 未加载且参数漂移；wall time/sim time 混用；缺失 `tf2_ros`/`sensor_msgs_py` 依赖声明 |

### 3.2 逐包源码级核验

#### 1. `sky_sentinel_world`
- **实际职责**：纯 Gazebo Classic 场景资产包 + 离线几何工具/测试集，不包含长期运行 ROS 2 节点。
- **关键源码**：
  - `scripts/generate_assets.py`（`valve` L47、`gauge` L72、`cabinet` L89）
  - `scripts/device_state.py`（`read_configuration` L13、`build_model` L22，写入 `config/anomaly_ground_truth.yaml`）
  - `scripts/generate_navigation_obstacles.py`（`all_models` L57，向 `worlds/sky_sentinel_utility_tunnel_world.world` 写入 `m04_*` 障碍块）
  - `scripts/show_world.py`（L12，拼装世界并拉起独立 `gazebo`）
- **问题与评价**：作为资源包边界清晰，但 `CMakeLists.txt`（L1–7）未注册 `BUILD_TESTING`，导致 `test/` 下 5 项测试无法通过 `colcon test` 执行；同时世界文件未提供标准 ROS 2 launch 入口，导致 `m0_5_start.py`、`m1_mode_a_start.py`、`m3/run.py` 各自重复做 `.world` 渲染注入。

#### 2. `sky_sentinel_gt_plugin`
- **实际职责**：Gazebo Classic C++ `WorldPlugin`（`src/ground_truth_plugin.cpp`，`sky_sentinel::GroundTruthPlugin` L17，`GZ_REGISTER_WORLD_PLUGIN` L206），以 `world_->SimTime()` 50 Hz 发布：
  - `/sky_sentinel/gt/model_pose`（`nav_msgs/Odometry`，`world -> iris_mid360`）
  - `/sky_sentinel/gt/imu_pose`（`nav_msgs/Odometry`，`world -> iris_mid360::ros_imu_link`）
  - `/sky_sentinel/gt/lidar_pose`（`nav_msgs/Odometry`，`world -> iris_mid360::mid360_link`）
- **问题与评价**：这是目前全仓最符合标准 ROS 2 / Gazebo 工程规范的单一职责插件包，无外部脚本依赖。轻微改进项为补齐 `package.xml` 的 `gazebo_dev` 依赖及处理模型重新 spawn 时的指针刷新（L129–150）。

#### 3. `sky_sentinel_motion_test`
- **实际职责**：M0.6.2 正式实现的受控运动测试与安全监控包，代码量占 `drone_ws/src` 的 59%（3,417 行）。核心模块包括：
  - `MotionTestNode`（`motion_test_node.py:57`）、`PX4ControlAdapter`/`MockPX4Adapter`/`SITLPX4Adapter`（`px4_adapter.py:194,411,474`）
  - `MotionStateMachine`（`motion_state_machine.py:93`，13 态非阻塞状态机 + 5 阶段 `AbortPhase`）
  - `SafetyGuard`（`safety_guard.py:36`）、`HealthMonitor`（`health_monitor.py:59`）、`TrajectoryManager`（`trajectory_manager.py:78`）
  - `TelemetryRecorder`（`telemetry_recorder.py:162`）、`MotionVisualizer`（`visualizer.py:27`）
- **关键工程缺陷（源码证据）**：
  1. **严重反向依赖外部 `scripts/`**：`common.py:12-64` 通过 `find_repo_root()` 硬编码查找源码仓并在 import 阶段执行 `sys.path.insert(0, _SCRIPTS_DIR)`（L32），导入 `m061r2.{transforms,time_align,px4_preflight}` 和 `m061r1.geometry`；`px4_adapter.py:550` 与 `safety_guard.py:101` 进一步反向 `from m063_instance import Instance`。这违反了 ROS 2 包可独立安装与分发的根本原则。
  2. **节点自身为空转观察壳，控制权被外置脚本越权接管**：`motion_test_node.py:315,325` 在 `_on_timer()` 中硬编码 `operator_authorized=False`、`precheck_ok=False` 且全文件从未调用 `self.fsm.start_mission()`。M0.6.3 真实飞行由 `scripts/m063_run.py:60-119` 实例化 `MotionTestNode` 后调用 `node._timer.cancel()`、篡改 `node.mode`、注入 `attach_sitl()`（且 `px4_adapter.py:556-557` 会销毁 `_ack_sub`/`_land_sub` 转而依赖外部 `px4-listener` CLI 轮询 uORB）。
  3. **死配置与硬编码路径**：`launch/motion_test.launch.py:19-28` 未加载 `config/motion_test_default.yaml`；`motion_test_node.py:64-75` 硬编码源码目录路径而非通过 `ament_index_python` 解析共享资源；`package.xml` 遗漏 `python3-numpy`。

#### 4. `sky_sentinel_exploration`
- **实际职责**：M1 Mode A 自主探索适配包，通过 `launch/mode_a_exploration.launch.py` 拉起 Underlay 的 4 个节点（`my_mission/fuel_input_bridge`、`waypoint_generator`、`exploration_manager/exploration_node`、`plan_manage/traj_server`）并挂载自有 `ModeAExplorationSupervisor`（`exploration_supervisor.py:40`）。
- **关键工程缺陷（源码证据）**：
  1. **业务监督节点与测试假定位驱动混包**：`gazebo_kinematic_driver.py:34`（消费 `/planning/pos_cmd`、调 `/set_entity_state` 瞬移模型并伪造 `/Odometry` 与 `/cloud_registered`）本质上是**无 PX4 测试夹具**，却作为正式节点打包在 `sky_sentinel_exploration` 中，且被 M2-Final/M3 跨阶段直接复用。
  2. **配置死文件与参数漂移**：`config/mode_a_tunnel.yaml` 未被任何 launch/节点加载且格式非标准 ROS 2 参数树；其 `sensor_z_offset=0.14`（L18）已与 `gazebo_kinematic_driver.py:45` 及 `scripts/m3/run.py:236` 的 `0.16` 漂移；`min_exploration_s_before_idle_stop=12.0`（L52）与 `termination_policy.py:28` 的 `10.0` 不一致。
  3. **时间基准混用与 I/O 隐患**：`gazebo_kinematic_driver.py:101-103` 与 `exploration_supervisor.py:148-149,336-360` 使用 wall time 积分或判断超时，在 Gazebo RTF 波动（实测 ~0.5）或暂停时会失真；`exploration_supervisor.py:373` 在 1 Hz 回调中全量写盘；`package.xml` 缺失 `tf2_ros`、`sensor_msgs_py`。

---

## 四、`scripts/` 目录全量审计与分类（61 个代码文件 + 5 个配置）

### 4.1 四维分类总览

| 类别 | 定义 | 文件数（代码） | 代码行数 | 占比 | 处置原则 |
|---|---|---:|---:|---:|---|
| **A. 工程辅助脚本** | 构建、环境加载、进程监管、探针、启动包装 | 13（+5 配置） | 1,173 | 19.5% | **保留在 `scripts/`**（逐步用 ROS 2 launch 简化其内部拼装逻辑） |
| **B. 实验与评估工具** | 数据采集、离线分析、回放、打分、录屏、故障注入 | 24（含 2 个 B/C 混合） | 2,196 | 36.5% | **纯实验工具留在 `scripts/`（或独立 `tools/`）**；剥离其中混入的业务运行时逻辑 |
| **C. 核心业务逻辑** | 定位桥接、TF 锚定、坐标/时间/预检库、地图交接、规划/恢复、任务闭环、监控节点 | **19** | **2,452** | **40.8%** | **核心整改对象：按业务域迁入正式 ROS 2 Package** |
| **D. 临时/过时原型** | 早期被后续里程碑替代的一次性采集/原型脚本 | 5 | 192 | 3.2% | 确认无回归测试依赖后归档或清理（本轮不删） |
| **合计** | — | **61** | **6,013** | **100%** | — |

### 4.2 重点识别：19 个 C 类核心业务文件（+2 个 B/C 混合）全明细

#### （1）底座公共能力：定位桥接、TF 锚定与公共基础库（9 个文件，958 行）

| 文件 | 行数 | 关键类/函数与行号 | ROS 2 接口 / 角色 | 当前引用方 | 推荐归属目标包 |
|---|---:|---|---|---|---|
| `scripts/m05_time.py` | 15 | `epoch_sample_us` (L2), `dds_sample_us` (L8) | 纯数学/时钟换算库 | `m05_lio_bridge.py:7`, `tests/test_m05_time.py` | `sky_sentinel_motion`（或 `sky_sentinel_common`） |
| `scripts/m05_lio_bridge.py` | 43 | `SimBridge(LioPx4Bridge)` (L9), `odom_callback` (L17) | 常驻节点 `lio_px4_bridge`：`/Odometry` + `/fmu/out/timesync_status` → `/fmu/in/vehicle_visual_odometry` | `m0_5_start.py:367`, `m063_ev_jump.py:6` | `sky_sentinel_motion`（PX4 适配与定位桥接） |
| `scripts/m05_world_math.py` | 21 | `anchor_from_sample` (L5), `stable_anchor` (L12) | 刚体静态标定数学库 | `m05_world_anchor.py:18`, `tests/test_m05_world_anchor.py` | `sky_sentinel_mapping`（或 `sky_sentinel_common`） |
| `scripts/m05_world_anchor.py` | 129 | `WorldAnchor(Node)` (L25), `on_odom` (L61) | 常驻节点 `m05_world_anchor`：一次性标定并发布 `/tf_static` (`world->camera_init`) | `m0_5_start.py:364`, `motion_test_node.py:141` | `sky_sentinel_mapping`（世界参考系管理） |
| `scripts/m061r1/geometry.py` | 51 | `vehicle_radius` (L21), `audit` (L31) | SDF 碰撞包络与净空计算库 | `sky_sentinel_motion_test/common.py:64`, `m2/check_world.py`, `m2r1/geometry.py`, `m063_clearance.py` | `sky_sentinel_motion`（公共几何/安全库） |
| `scripts/m061r2/transforms.py` | 173 | `enu_to_ned_pos` (L39), `enu_flu_to_ned_frd_quat` (L71), `assert_same_reference_point` (L113), `OneShotWorldAnchorGuard` (L145) | 显式坐标系变换与参考点守卫库 | `sky_sentinel_motion_test/common.py:35-51`（被全包复用） | `sky_sentinel_motion`（或独立公共库包） |
| `scripts/m061r2/time_align.py` | 183 | `audit_timestamps` (L35), `align_by_sim_timestamp` (L71) | 严格仿真时间戳审计与对齐库 | `sky_sentinel_motion_test/common.py:52-57`, `telemetry_recorder.py:25` | `sky_sentinel_motion`（遥测与对齐库） |
| `scripts/m061r2/px4_preflight.py` | 230 | `PreflightVerdict` (L21), `evaluate_preflight` (L91), `run_live_preflight` (L189) | Fail-closed PX4 二进制与只读参数安全预检库 | `sky_sentinel_motion_test/common.py:58-63`, `m063_instance.py:9` | `sky_sentinel_motion`（安全预检子模块） |
| `scripts/m063_instance.py` | 113 | `Instance` (L43), `check` (L83), `configure_hover` (L93) | SITL 进程/Socket 隔离与 uORB 只读校验 | `sky_sentinel_motion_test/{safety_guard,px4_adapter}.py`, `m063_run.py` | `sky_sentinel_motion`（SITL 会话守卫） |

#### （2）M2 地图管理、三维规划与局部避障（7 个文件，1,040 行）

| 文件 | 行数 | 关键类/函数与行号 | ROS 2 接口 / 角色 | 推荐归属目标包 |
|---|---:|---|---|---|
| `scripts/m2/read_tree.cpp` | 38 | `main()`（链接 `-loctomap`） | 解析 `.bt` 为 Z/Y/X 三态体素字节流（0=未知,1=自由,2=占据） | `sky_sentinel_mapping`（作为 C++ 工具/库编译，替代 `build_reader.sh` 手工编译） |
| `scripts/m2/capture.py` | 59 | `save_snapshot()` | 调 `/octomap_binary` 固化 `.bt` 快照 + SHA-256/坐标锚点 `.json` 元数据 | `sky_sentinel_mapping`（地图快照与版本管理） |
| `scripts/m2/navigation.py` | 172 | `Volume` (L21, 3D EDT/六层投影/球扫掠), `Planner` (L85, 包装 `LayeredGlobalPlanner`), `Mission` (L142) | M2–M3 核心共用体素地图与规划引擎 | `Volume` → `sky_sentinel_mapping`；`Planner` → `sky_sentinel_navigation` |
| `scripts/m2/plan.py` | 41 | CLI 多目标离线规划入口 | 串联 `Volume` + `Planner` + `Mission` | `sky_sentinel_navigation`（CLI/测试入口） |
| `scripts/m2r1/recovery.py` | 26 | `recover()` | 有界水平“狗腿”局部绕行恢复算法（APF 停滞兜底） | `sky_sentinel_navigation`（局部避障与恢复子模块） |
| `scripts/m2r1/live.py` | 275 | `Worker(Node)` (L59–81, 节点 `r1_planning_worker`), `apply_snapshot()` (L46) | 常驻规划节点：订阅 `/r1/request`、叠加增量占据与遮挡列失效、发布 `/r1/candidate` | `Worker` → `sky_sentinel_navigation`（升级为正式规划服务/Action 节点）；试验脚本部分留在 `scripts/` |
| `scripts/m2final/trial.py` | 429 | `Trial(Node)` (L29–412, 节点 `final_feedback`), `cloud()` (L113), `accept()` (L199), `recover_route()` (L296), `advance()` (L335) | 路径版本化管理、提前 HOLD、撤销、APF/局部恢复/全局重规划仲裁、路径步进发布 | 核心导航执行/重规划仲裁逻辑 → `sky_sentinel_navigation`；柱体注入/试验驱动剥离回 `scripts/` |

#### （3）M3 探索→导航任务编排与运行时监控（3 个文件，454 行）

| 文件 | 行数 | 关键类/函数与行号 | ROS 2 接口 / 角色 | 推荐归属目标包 |
|---|---:|---|---|---|
| `scripts/m3/monitor.py` | 24 | `obstruction()` | 基于 `cKDTree` 的无先验前向走廊点云障碍聚类检测 | `sky_sentinel_navigation`（动态障碍监测模块） |
| `scripts/m3/view.py` | 50 | `show()` | 发布 `/m3/view` Marker（任务状态、覆盖率条、三态切片） | `sky_sentinel_mission`（任务态势可视化） |
| `scripts/m3/run.py` | 380 | `Mission(Trial)` (L51–335), `explore()` (L208), `capture()` (L80), `navigate()` (L298), `observe()` (L150) | 完整双阶段任务编排器：Mode A 探索监控 → 交接窗口探测 → 控制权释放 → 快照绑定 → Mode B 多目标导航与动态重规划 | 状态机/交接/编排核心 → `sky_sentinel_mission`；实验进程拉起与柱体注入剥离回 `scripts/` |

#### （4）需拆分剥离的 B/C 混合文件（2 个文件，361 行）
- `scripts/m063_run.py`（215 行）：名义上是 M0.6.3 实验脚本，但实际上直接越权接管了 `MotionTestNode` 的 SITL 定时循环、uORB 反馈同步和飞行执行。**其中的正常飞行执行与 uORB 同步必须收回 `sky_sentinel_motion` 节点内部**，仅把故障注入编排留在实验脚本中。
- `scripts/m2/scenarios.py`（146 行）：主体为离线 8 场景回归测试，但其 `local_trial()`（L25–55，实例化 `LocalCostVolumeAPF` 对实测点云积分试算）被 `m2final/trial.py` 和 `m3/run.py` 在运行时直接调用。**`local_trial()` 必须抽离进 `sky_sentinel_navigation`**。

### 4.3 明确适合继续保留在 `scripts/` 的脚本（不盲目迁移）
- **A 类工程辅助（13 个）**：`build.sh`、`env.sh`、`m0_5_start.{sh,py}`、`m0_5_stop.sh`、`m05_service_ready.py`、`m05_tf_ready.py`、`m062_start.{sh,py}`、`m1_mode_a_start.{sh,py}`、`m3/run.sh`（注：`m2/build_reader.sh` 在 `read_tree.cpp` 迁入 `sky_sentinel_mapping` CMake 后自然退休）。
- **纯 B 类实验与离线分析（22 个）**：`m063_{capture,clearance,ev_jump,fault,fault_score,score,trial,ulog}.py`、`m061r1/analyze_static.py`、`m061r2/{analyze_static_r2,collect_static_r2}.py`、`m2/{check_world,replay}.py`、`m2r1/{check_live,check_voxels,evaluate_apf,forces,geometry,residuals}.py`、`m2final/{record,score}.py`、`m3/audit.py`。这些脚本服务于数据采集、离线回放、统计绘图与故障注入，**留在 `scripts/` 是合理且健康的**。
- **D 类过时原型（5 个）**：`m061_geometry_audit.py`、`m061r1/{collect_gt,collect_static,dry_run,plot_geometry}.py`，待确认不再被历史回归测试引用后可统一归档。

---

## 五、Underlay（`mid360-uav-sim`）算法复用审计

### 5.1 Mode A 复用矩阵

| 模块 | Underlay 源码位置 | 复用状态 | SkySentinel 适配/封装方式 | 缺口与说明 |
|---|---|---|---|---|
| **SDFMap** | `FUEL/fuel_planner/plan_env/src/{sdf_map,map_ros}.cpp` | **直接复用** | `mode_a_exploration.launch.py:85-127` 适配 76×32×6m 管廊，重映射 `/cloud_registered` 与 `/fuel/map_pose` | 仅与 `exploration_supervisor` 统计覆盖率联动；未与 Mode B 地图在线共享 |
| **FrontierFinder** | `FUEL/fuel_planner/active_perception/src/frontier_finder.cpp` | **直接复用** | 启用 `frontier.use_360_lidar: True`；订阅 `/planning_vis/frontier` | `m3/run.py:175` 需手工改写 frame_id（`world -> camera_init`）供 RViz 显示 |
| **LKH TSP** | `FUEL/fuel_planner/utils/lkh_tsp_solver/src/lkh_interface.cpp` | **小幅适配** | `_prepare_tsp_dir()` 在 `/tmp/skysentinel_lkh_tsp` 生成可写 `single.par` 避免写入只读 Underlay | 目录生成发生在 launch 解析期有文件系统副作用，宜规范到临时运行目录 |
| **Kinodynamic A\*** | `FUEL/fuel_planner/path_searching/src/kinodynamic_astar.cpp` | **直接复用** | 通过 launch 参数开启 `manager.use_kinodynamic_path: True` | 完整复用，无重复实现 |
| **B-spline** | `FUEL/fuel_planner/bspline` + `bspline_opt` | **直接复用** | 开启 `manager.use_optimization: True`；`exploration_supervisor` 统计轨迹 | 完整复用，无重复实现 |
| **FastExplorationFSM** | `FUEL/fuel_planner/exploration_manager/src/fast_exploration_fsm.cpp` | **复用规划，隔离控制** | 通过 `/move_base_simple/goal` → `waypoint_generator` 触发；隔离原有 `mode_a_offboard_mission` | 探索阶段输出 `/planning/pos_cmd` 尚未接入 PX4 控制适配层 |
| **traj_server** | `FUEL/fuel_planner/plan_manage/src/traj_server.cpp` | **复用至 `/planning/pos_cmd`** | 在 M1/M3 中仅接入 `gazebo_kinematic_driver` | 尚未对接 `sky_sentinel_motion` 执行真实 PX4 飞行 |
| **fuel_input_bridge** | `my_mission/my_mission/fuel_input_bridge.py` | **直接复用** | launch 直接拉起，按 `sensor_z_offset` 平移 `/Odometry` 发布 `/fuel/map_pose` | `sensor_z_offset` 存在 0.14m vs 0.16m 配置漂移 |

### 5.2 Mode B 复用矩阵

| 模块 | Underlay 源码位置 | 复用状态 | SkySentinel 适配/封装方式 | 缺口与说明 |
|---|---|---|---|---|
| **laser_mapping (`FAST_LIO`)** | `FAST_LIO/src/laserMapping.cpp` | **直接复用（仅 M0.5/M0.6）** | 注入自研调优参数 `config/m061r2/fast_lio_mid360.yaml`（体素 `0.2m` 修复 Z 轴棘轮偏差） | M1/M2/M3 运动学实验用 `gazebo_kinematic_driver` 假里程计替代，未在探索/导航闭环中接入真实 FAST-LIO2 |
| **lio_px4_bridge** | `lio_px4_bridge/lio_px4_bridge/lio_px4_bridge.py` | **子类适配** | `scripts/m05_lio_bridge.py` 继承 `LioPx4Bridge`，重写 `timesync_callback`/`odom_callback` 修正仿真时钟 | 目前留在 `scripts/`，需迁入正式包 |
| **OctoMap** | 系统 `octomap_server_node`（Underlay 无源码） | **部分复用（快照源）** | `m3/run.py:225` 启动 `octomap_server_node`，`m2/capture.py` 抓 `/octomap_binary` 存 `.bt` | 仅做交接快照，未提供常驻地图服务与增量清除（障碍移走后无法清图） |
| **octomap_height_layer_server** | `octomap_height_layer_server/src/octomap_height_layer_server.cpp` | **未接入（已旁路）** | 由 `scripts/m2/navigation.py:60-77` 的 `Volume.layers()`（3D EDT + 球扫掠余量）替代 | 旁路原因合理（原 C++ 节点 Rule 3 将未知体素降级为 FREE），应明确将其定位为 SkySentinel 自研地图层替代模块并收入 `sky_sentinel_mapping` |
| **layered_global_planner** | `my_mission/my_mission/layered_global_planner.py` | **进程内库级复用（Monkey-Patch）** | `scripts/m2/navigation.py:85-140` 实例化后替换 `global_pub`/`layered_pub`，同步直调回调 | 依赖 Underlay 内部私有回调与属性，升级脆弱；需收敛为独立 `sky_sentinel_navigation` 封装节点 |
| **local_cost_volume_apf** | `my_mission/my_mission/local_cost_volume_apf.py` | **双实例分权复用（未控机）** | 进程 1 只用于消费 `/mode_b/local_cost_points`；进程内实例 2 由 `local_trial()` 同步积分试算 | 在线 `/mode_b/velocity` 从未驱动运动；需明确其与真实运动控制器的接口 |
| **global_replan_manager** | `my_mission/my_mission/global_replan_manager.py` | **直接复用** | 独立进程运行，通过 `/mode_b/replan_request` → `/mode_b/goal` 回显触发重规划 | 仅做 0.5s 消抖回显，功能较薄，已由 `Trial` 接管核心版本/撤销仲裁 |
| **camera_capture_node** | `my_mission/my_mission/camera_capture_node.py` | **尚未接入** | 全仓无调用，保留 `/camera/capture` 接口 | 留待 M4 视觉感知与采集模块复用/包装 |
| **layered_path_offboard** | `my_mission/my_mission/layered_path_offboard.py` | **显式禁止/替代** | 列入 `control_isolation.py` 黑名单；由 SkySentinel 自研 `sky_sentinel_motion_test` 替代 | 正确决策：旧节点缺乏 fail-closed 预检与安全守卫 |

### 5.3 明确四分界：原算法 vs 自研业务 vs 适配层 vs 缺失能力

- **原工程已有算法（直接继承，不重写）**：Mid-360 插件、FAST-LIO2、FUEL（SDFMap / FrontierFinder / LKH TSP / Kinodynamic A* / B-spline / traj_server）、OctoMap、3D A*（`LayeredGlobalPlanner`）、APF（`LocalCostVolumeAPF`）、`camera_capture_node`。
- **SkySentinel 自主开发的业务逻辑**：科幻工业管廊世界与设备状态体系、50 Hz 仿真时间 Ground Truth 插件、Fail-closed PX4 安全预检与 13 态非阻塞运动状态机、双时钟健康监测、一次性静态世界锚定、基于 3D EDT 与球体扫掠净空的三态体素地图与版本化交接、路径版本撤销与有界狗腿局部恢复、无先验前向走廊障碍监测、探索覆盖率/终止策略与双阶段任务编排。
- **SkySentinel 对原算法的适配层**：`m05_lio_bridge.py`（时钟适配）、`mode_a_exploration.launch.py`（管廊参数与 LKH 临时目录）、`navigation.py:Planner` & `scenarios.py:local_trial`（Mode B 同步封装）、`control_isolation.py`（控制源互斥审计）。
- **目前仍然缺失的系统能力**：
  1. **探索/导航与真实 PX4 运动控制的统一执行链路**（消除运动学瞬移轨与 SITL 轨的割裂）。
  2. **动态障碍移除后的地图清理与持续在线建图更新**（当前 `apply_snapshot` 只增不减）。
  3. **全管廊（A–H 全区）而非限定 A 区的探索与导航闭环**。
  4. **工业设备视觉感知、图像质量校验、异常识别与证据采集**（M4）。
  5. **多目标巡检任务调度、观察位姿对准、巡检结果归档与结构化报告**（M5/M6）。

---

## 六、M0–M3 现有成果与真实调用链审计

回到实际源码（而非仅看验收报告），M0–M3 当前形成了**两条完全独立的运行轨道**：

1. **轨道一：M0.5 + M0.6.x（真实 PX4 SITL + FAST-LIO2 轨道，仅限 A 区固定短轨迹）**
   - 启动入口：`scripts/m0_5_start.py` → 拉起 `MicroXRCEAgent`、`gzserver`（注入 `sky_sentinel_gt_plugin`）、`px4`、`FAST-LIO`（`config/m061r2/fast_lio_mid360.yaml`）、静态 TF、`scripts/m05_world_anchor.py`、`scripts/m05_lio_bridge.py`。
   - 控制入口：`scripts/m063_trial.py` → `scripts/m062_start.py` → `scripts/m063_run.py` → 实例化 `sky_sentinel_motion_test.MotionTestNode`，取消其内部定时器，直接调 `SITLPX4Adapter.attach_sitl(Instance)` 并在外部循环 `fsm.tick()` 发布 `/fmu/in/{offboard_control_mode,trajectory_setpoint,vehicle_command}`。
   - **现状局限**：M0.6.3 正常三轮短往返通过，但部分失效保护与移动中故障仍受阻；且该轨道**完全未接入** M1 探索、M2 规划或 M3 任务编排。

2. **轨道二：M1 + M2 + M3（纯运动学无 PX4 轨道，仅限限定 A 区）**
   - 启动与编排入口：`scripts/m3/run.sh` → `scripts/m3/run.py`（`Mission(Trial)`，继承自 `scripts/m2final/trial.py`）。
   - 探索阶段：拉起 `gzserver` + `sky_sentinel_exploration/gazebo_kinematic_driver` + `octomap_server_node` + `sky_sentinel_exploration/mode_a_exploration.launch.py`（FUEL 全栈 + `exploration_supervisor`）。FUEL 输出 `/planning/pos_cmd` → `gazebo_kinematic_driver` 调 `/set_entity_state` 平移模型并伪造 `/Odometry` 与 `/cloud_registered`。
   - 交接阶段：`Mission` 监控 `/sky_sentinel/mode_a/status` 达标 → 探测安全高度与目标净空 → 杀掉 Mode A 进程组确认 `/planning/pos_cmd` 发布者归零 → 调 `scripts/m2/capture.py` 抓 `/octomap_binary` 存 `snapshot.bt`。
   - 导航阶段：`Mission` 创建唯一 `/planning/pos_cmd` 发布者 → 拉起 `local_cost_volume_apf`、`global_replan_manager`、`scripts/m2r1/live.py --worker` → `Mission` 沿路径按 `0.014m` 步长发 `/planning/pos_cmd` → `scripts/m3/monitor.py` 检测到走廊点云聚类立即发 HOLD → 经 `cost` 确认后撤销旧路径 → 依次尝试 `local_trial()`（APF）、`m2r1/recovery.py`（狗腿绕行）或 `GlobalReplanManager` + `Worker`（3D A* 全局重规划）。
   - **现状局限**：无 FAST-LIO2、无 PX4 动力学、全流程业务代码全部居住在 `scripts/m2*` 与 `scripts/m3/` 下，且与 `sky_sentinel_motion_test` 零连接。

---

## 七、当前架构客观评价与问题分级

### A. 当前架构评价（客观六维评估）

| 维度 | 当前评级 | 客观评价 |
|---|---|---|
| **软件工程成熟度** | ★★☆☆☆（原型验证期偏强，产品化不足） | 测试意识、可复现证据链、fail-closed 安全意识非常出色（远超一般仿真脚本项目）；但代码组织仍停留在“按里程碑文件夹（`m061r2/m2/m2r1/m2final/m3`）增量堆叠脚本”的科研实验态。 |
| **模块化程度** | ★★★☆☆（逻辑模块清晰，物理封装失位） | 单个模块职责其实划分得比较清楚（如 `transforms.py`、`px4_preflight.py`、`Volume`、`monitor.py`、`termination_policy.py`），但物理上散落于 `scripts/`，缺乏统一包边界与接口契约。 |
| **ROS 2 架构合理性** | ★★☆☆☆（薄弱） | 存在 ROS 2 包反向 `sys.path` 导入 `scripts/`、Node 被外部脚本取消定时器接管、用 `std_msgs/String` 传非结构化 JSON 代替 ROS 2 Service/Action、YAML 死配置等典型反模式。 |
| **业务代码与脚本比例** | ★★☆☆☆（倒挂） | `scripts/` 代码量（6,013 行）超过 `drone_ws/src/`（5,791 行），且超过 40% 的 `scripts/` 代码（2,452+ 行）属于核心业务逻辑。 |
| **Underlay 依赖程度** | ★★★★☆（复用策略总体合理，局部耦合偏紧） | 正确复用了 FAST-LIO2、FUEL、OctoMap、3D A*、APF，没有重复造轮子；但对 `LayeredGlobalPlanner` 和 `LocalCostVolumeAPF` 的进程内 Monkey-Patch 耦合过深。 |
| **后续扩展能力（面向 M4–M6）** | ★★☆☆☆（当前直接扩展风险高） | 若直接在 `scripts/m3/run.py` 上继续继承/堆叠视觉感知、多目标巡检和结果管理，类继承链（`Node -> Trial -> Mission -> InspectionMission`）与脚本耦合将迅速失控。 |

### B. 问题分级清单

#### 1. 必须整改（阻塞后续 M4–M6 产品化）
1. **消除 `sky_sentinel_motion_test` 对 `scripts/` 的反向依赖**：将 `m061r2/{transforms,time_align,px4_preflight}.py`、`m061r1/geometry.py`、`m063_instance.py` 与 `m05_{time,lio_bridge}.py` 迁入正式 ROS 2 Package，彻底移除 `common.py` 中的 `sys.path.insert`。
2. **让 `MotionTestNode` 成为自洽的 ROS 2 控制执行节点**：收回被 `scripts/m063_run.py` 越权接管的执行循环与状态同步，对外提供标准 ROS 2 控制接口（如轨迹/目标跟踪 Action 或 Service），统一抽象“运动学仿真后端”与“PX4 SITL 后端”，消除双轨割裂。
3. **将 M2/M3 核心业务逻辑迁入正式 ROS 2 Package**：
   - 地图体素、EDT、快照、版本管理、`read_tree.cpp` 与 `m05_world_anchor.py` → `sky_sentinel_mapping`
   - 3D A* 封装、APF 试算、狗腿恢复、路线版本仲裁与走廊障碍监测 → `sky_sentinel_navigation`
   - 探索→交接→多目标导航状态机与编排 → `sky_sentinel_mission`
4. **修复死配置与参数漂移**：废除或统一加载 `motion_test_default.yaml` 与 `mode_a_tunnel.yaml`，统一 `sensor_z_offset`（0.14 vs 0.16）等关键外参为单一事实来源（Single Source of Truth）。
5. **用标准 ROS 2 接口替代脚本进程内继承与 JSON 字符串粘合**：拆解 `Mission(Trial)` 巨型继承链，将 `/r1/request`、`/r1/candidate` 等临时 JSON 话题重构为清晰的 Service/Action 或强类型接口，分离“任务编排”与“导航执行”。

#### 2. 建议优化（显著提升工程质量与可维护性）
1. **剥离纯验证夹具 `gazebo_kinematic_driver`**：将其从正式业务包 `sky_sentinel_exploration` 移出（例如放入运动后端适配层或独立仿真夹具模块），避免业务包与假定位瞬移驱动混杂。
2. **统一时间基准**：修复 `exploration_supervisor.py` 与 `gazebo_kinematic_driver.py` 中的 wall time / sim time 混用，借鉴 `HealthMonitor` 的双时钟模型（仿真时间用于运动与定位，单调墙钟仅用于检测仿真暂停/断连）。
3. **补齐构建元数据与测试集成**：在 `sky_sentinel_world/CMakeLists.txt` 接入 `colcon test`，补齐 `sky_sentinel_exploration`、`sky_sentinel_motion_test`、`sky_sentinel_gt_plugin` 的 `package.xml` 缺失依赖，并将 `exploration_supervisor` 的 1 Hz 全量写盘改为事件触发/低频增量持久化。
4. **支持动态障碍移除清图与多障碍并行监测**：解决 `apply_snapshot` 只增不减与 `self.watch` 单障碍锁定限制。

#### 3. 可以保留（现状合理，无需折腾）
1. **Underlay 只读 + Overlay 增量复用架构**：继续保持对 `mid360-uav-sim` 只读，不复制完整 `drone_ws`，不重写 FUEL、FAST-LIO2、PX4 或 3D A* 核心算法。
2. **`sky_sentinel_gt_plugin` 与 `sky_sentinel_world` 的清晰定位**：保持其轻量、聚焦的插件/资源职责，仅做小幅接口与 launch 补齐。
3. **Fail-closed 安全预检与控制源互斥审计机制**：`px4_preflight`、`SafetyGuard`、`control_isolation` 与 `enable_real_control: false` 默认守卫是项目的核心工程亮点，完整保留。
4. **纯实验/评估/故障注入/环境辅助脚本留在 `scripts/`**：`build.sh`、`env.sh`、数据统计/绘图/录屏/ULog 解析与故障注入脚本继续留在 `scripts/`，不为了形式强行包装成 ROS 2 Package。

---

## 八、目标产品架构设计

### 8.1 推荐的 ROS 2 Package 布局（实用主义，不建空包）

为避免过度拆包导致维护成本飙升，同时确保 M4–M6 有清晰落脚点，推荐演进为 **8 个聚焦业务包 + 1 个轻量接口包（按需）**，其中 4 个基于现有包演进/更名，4 个按阶段渐进新建：

| 目标 Package | 来源策略 | 核心职责 | Underlay 复用 vs 自主实现 |
|---|---|---|---|
| `sky_sentinel_world` | **保留增强** | 工业管廊 Gazebo World、6 类巡检设备资产与状态切换、统一场景 launch | 自主实现（复用系统 `gazebo_ros`） |
| `sky_sentinel_gt_plugin` | **保留微调** | 50 Hz 仿真时间真值发布插件（仅用于评测与一次性静态锚定） | 自主实现（C++ WorldPlugin） |
| `sky_sentinel_mapping` | **新建（阶段一）** | `world->camera_init` 一次性静态锚定、OctoMap 快照与版本化管理（含 C++ `read_tree`）、3D EDT 三态体素图、六层高度图生成、动态占据增量更新与清理 | 复用 `octomap_server_node`；三态体素/EDT/六层图/版本交接由 SkySentinel 自主实现 |
| `sky_sentinel_exploration` | **保留净化** | Mode A 自主探索适配、覆盖率/区域进度追踪、探索历史与确定性终止策略、控制隔离审计（移出 `gazebo_kinematic_driver`） | 复用 Underlay FUEL 全栈（`SDFMap`/`FrontierFinder`/`LKH`/`Kinodynamic A*`/`B-spline`/`traj_server`/`fuel_input_bridge`）；监督与终止策略自主实现 |
| `sky_sentinel_navigation` | **新建（阶段一）** | 3D 全局路径规划节点（封装 `LayeredGlobalPlanner`）、局部避障与有界恢复（封装 `LocalCostVolumeAPF` + 狗腿恢复）、前向走廊动态障碍监测、路径版本化/撤销/重规划仲裁 | 复用 Underlay `layered_global_planner`/`local_cost_volume_apf`/`global_replan_manager` 算法；安全扫掠、版本撤销、狗腿恢复与走廊监测自主实现 |
| `sky_sentinel_motion` | **由 `sky_sentinel_motion_test` 演进重构** | 统一运动执行与安全控制层：PX4 SITL 适配器、仿真时钟 `lio_px4_bridge`、坐标系/时间/SDF 几何公共库、Fail-closed 安全预检与守卫、双时钟健康监测、13 态飞行状态机、可插拔后端（`SITL` / `KINEMATIC` / `MOCK`）、遥测与可视化 | 复用 Underlay `FAST-LIO2`、`lio_px4_bridge` 基类、`px4_msgs`；安全守卫、状态机、统一后端抽象自主实现 |
| `sky_sentinel_perception` | **新建（阶段三 / M4）** | 工业设备图像采集管理（封装 `/camera/capture`）、图像质量评估、视觉检测与异常分析（阀门泄漏、仪表读数、电气柜门/指示灯）、GT 严格隔离与推理结果输出 | 复用 Underlay `camera_capture_node` 采集链路；质量校验、检测与异常分析模型自主实现 |
| `sky_sentinel_mission` | **新建（阶段一骨架，阶段四补齐巡检）** | 顶层任务编排与调度：探索→地图交接→多目标导航→设备对准拍照→感知分析→异常归档→返航降落；内含巡检目标队列调度、结果归档与报告生成（无需在初期将 `inspection` 与 `mission` 强拆成两包，待代码规模增长后再视需要拆分） | 完全自主实现 |

> 注：共享自定义 ROS 2 `.msg/.srv/.action` 接口可在阶段一视需求收敛到独立的 `sky_sentinel_msgs`（`ament_cmake`），避免 Python 业务包之间循环依赖。

### 8.2 模块接口、通信与依赖关系

| 模块 | 主要输入 | 主要输出 | 通信机制 | 直接依赖 |
|---|---|---|---|---|
| `sky_sentinel_world` + `gt_plugin` | 场景配置/设备状态 YAML | Gazebo 仿真、传感器点云/IMU/图像、`/clock`、`/sky_sentinel/gt/*` | Gazebo + ROS 2 Topic | `gazebo_ros` |
| `sky_sentinel_mapping` | `/Odometry`、`/cloud_registered`、`/octomap_binary`、一次性 GT 锚定 | `/tf_static` (`world->camera_init`)、版本化地图快照服务、三态体素/六层高度图 | TF2、Service、Topic | `octomap_server`、`octomap_msgs` |
| `sky_sentinel_exploration` | `/Odometry`、`/cloud_registered`、`/sdf_map/occupancy_local`、`/planning_vis/frontier` | 探索 Action 反馈/结果、`/sky_sentinel/mode_a/status`、探索轨迹 `/planning/pos_cmd` | Action/Service + Topic | Underlay FUEL、`sky_sentinel_mapping` |
| `sky_sentinel_navigation` | 目标位姿 Action、版本化地图、`/Odometry`、`/livox/lidar/pointcloud`、`/cloud_registered` | 版本化参考路径/局部避障轨迹、障碍 HOLD/撤销/重规划事件 | Action + Service + Topic | Underlay Mode B 算法、`sky_sentinel_mapping` |
| `sky_sentinel_motion` | 轨迹/航点/悬停/起降执行指令、`/Odometry`、`/fmu/out/*`、传感器健康流 | `/fmu/in/*`（SITL 模式）或 `/set_entity_state`（Kinematic 仿真后端）、`/fmu/in/vehicle_visual_odometry`、诊断与遥测 | Action + Topic + TF2 | Underlay `px4_msgs`/`lio_px4_bridge` |
| `sky_sentinel_perception` | 巡检目标上下文 + 拍照/分析请求、`/camera/image_raw`（严禁输入 GT） | 原始图像归档、设备识别与异常状态（`normal`/`abnormal`/`unknown`/`analysis_failed`） | Service/Action + Topic | Underlay `camera_capture_node` |
| `sky_sentinel_mission` | 巡检任务清单（YAML/Action）+ 各子系统状态与结果 | 阶段调度指令（探索→交接→导航→对准→拍照分析→返航）、任务态势 RViz Marker、最终巡检报告 | Action Client + Topic | `mapping`、`exploration`、`navigation`、`motion`、`perception` |

### 8.3 整体软件架构图

```mermaid
flowchart TB
    subgraph SIM["仿真与感知底座（Gazebo + Underlay）"]
        W["sky_sentinel_world<br/>工业管廊与设备模型"]
        GT["sky_sentinel_gt_plugin<br/>50Hz 真值插件（仅评测/静态锚定）"]
        SEN["Mid-360 / IMU / Camera<br/>Gazebo 传感器"]
        LIO["Underlay FAST-LIO2<br/>/Odometry & /cloud_registered"]
        PX4["Underlay PX4 SITL<br/>+ Micro XRCE-DDS"]
    end

    subgraph CORE["SkySentinel 核心业务层（Overlay ROS 2 Packages）"]
        MAP["sky_sentinel_mapping<br/>静态锚定 / OctoMap快照 / 三态EDT / 六层图"]
        EXP["sky_sentinel_exploration<br/>Mode A 适配 / 覆盖率 / 终止策略<br/>（复用 Underlay FUEL 全栈）"]
        NAV["sky_sentinel_navigation<br/>3D A* / APF恢复 / 走廊障碍监测 / 路径版本仲裁<br/>（复用 Underlay Mode B 规划算法）"]
        MOT["sky_sentinel_motion<br/>统一运动状态机 / SafetyGuard / HealthMonitor<br/>LIO-PX4桥接 / 可插拔 SITL & Kinematic 后端"]
        PER["sky_sentinel_perception（M4）<br/>图像采集 / 质量检查 / 设备识别与异常分析<br/>（复用 camera_capture_node，严格隔离 GT）"]
        MIS["sky_sentinel_mission<br/>顶层任务编排 / 目标队列调度 / 结果归档与报告"]
    end

    subgraph OBS["观测与离线工程层"]
        RVIZ["RViz2 统一任务态势可视化"]
        SCR["scripts/（仅保留构建/启动/采集/离线评估/故障注入）"]
    end

    W --> SEN
    W --> GT
    SEN --> LIO
    LIO --> MAP
    GT -. "一次性静态锚定" .-> MAP
    GT -. "仅离线评测/可视化" .-> MOT

    MAP --> EXP
    MAP --> NAV
    LIO --> EXP
    LIO --> NAV
    LIO --> MOT
    SEN --> NAV
    SEN --> PER

    MIS -- "1. 探索 Action" --> EXP
    MIS -- "2. 快照交接 Service" --> MAP
    MIS -- "3. 导航/对准 Action" --> NAV
    MIS -- "4. 采集与识别 Action" --> PER
    MIS -- "起降/悬停/中止指令" --> MOT

    EXP -- "探索轨迹（互斥控制权）" --> MOT
    NAV -- "导航轨迹（互斥控制权）" --> MOT
    MOT -- "SITL: /fmu/in/* & VIO" --> PX4
    PX4 -- "/fmu/out/*" --> MOT

    MIS --> RVIZ
    MOT --> RVIZ
    NAV --> RVIZ
    SCR -. "受控启动与离线评测" .-> CORE
```

---

## 九、分阶段产品化改造计划

本计划按 5 个大阶段推进，聚焦最终业务效果与验收边界，不拆分为细碎微任务；具体类、函数与接口细节由各阶段实施时依据本蓝图自主落地。

### 第一阶段：核心业务代码归位与架构规范化（M4 前置必做）
- **最终要实现的效果**：彻底扭转“脚本大于业务包”的倒挂局面，使 M0–M3 全部核心业务代码作为标准 ROS 2 Package 可独立构建、参数化配置与组合启动，不再存在 ROS 2 包反向导入 `scripts/` 的现象，同时保持 M0–M3 全部现有回归测试通过。
- **需要开发/整理的实际业务模块**：
  1. 将 `sky_sentinel_motion_test` 演进重构为 `sky_sentinel_motion`：迁入 `transforms`/`time_align`/`px4_preflight`/`geometry`/`m063_instance`/`m05_time`/`m05_lio_bridge`，消除 `sys.path` 注入与死配置，收回 `m063_run.py` 越权接管的执行逻辑，使节点自洽运行。
  2. 新建 `sky_sentinel_mapping`：迁入 `m05_world_anchor`/`m05_world_math`、`m2/read_tree.cpp`（纳入 CMake 构建）、`m2/capture.py` 与 `m2/navigation.py:Volume`。
  3. 新建 `sky_sentinel_navigation`：迁入 `m2/navigation.py:Planner`、`m2/scenarios.py:local_trial`、`m2r1/recovery.py`、`m2r1/live.py:Worker`、`m3/monitor.py` 与 `m2final/trial.py` 的核心路径版本/仲裁逻辑。
  4. 新建 `sky_sentinel_mission`（骨架）：迁入 `m3/run.py` 的双阶段探索→交接→导航编排与 `m3/view.py`，剥离实验进程拉起与柱体注入回 `scripts/`。
  5. 净化 `sky_sentinel_exploration`：统一加载配置修复 `sensor_z_offset` 漂移、修正时间基准、将 `gazebo_kinematic_driver` 移出业务探索包并入统一运动后端抽象。
- **最终验收条件**：
  1. `colcon build` 与 `colcon test` 全量通过，`drone_ws/src/` 中 **0 处** `sys.path` 指向 `scripts/` 或反向 `import` `scripts/`。
  2. `motion_test_default.yaml`、`mode_a_tunnel.yaml` 等核心参数配置成为唯一运行时来源，无配置漂移。
  3. M0.5、M0.6.2、M0.6.3、M1、M2、M3 既有自动化回归测试与限定 A 区运动学闭环零回归。

### 第二阶段：自主导航与真实运动控制闭环打通（消除双轨割裂）
- **最终要实现的效果**：打通 `sky_sentinel_exploration` / `sky_sentinel_navigation` 到 `sky_sentinel_motion`（PX4 SITL + FAST-LIO2）的统一控制接口，使无人机不仅能在运动学模式下运行，还能在真实 PX4 SITL 动力学下完成“起飞 → 探索/导航 → 避障重规划 → 悬停对准 → 返航降落”，并扩展至 A 区之外的管廊跨区通行。
- **需要开发的实际业务模块**：
  1. `sky_sentinel_motion` 统一轨迹/航点跟踪接口（支持 `SITL` 与 `KINEMATIC` 可插拔后端）及 M0.6.3 遗留的移动中失效保护闭环验证。
  2. `sky_sentinel_navigation` 在线避障控制衔接（明确轨迹跟踪与 APF 避障/局部恢复的控制权切换）、动态障碍移除后的地图清理机制与多障碍监测。
  3. `sky_sentinel_mapping` 真实 FAST-LIO2 驱动下的在线建图与全管廊（A–H 区）快照交接。
- **最终验收条件**：
  1. 在真实 `PX4 SITL + FAST-LIO2` 下完成探索→交接→多目标导航闭环，全过程严格满足单控制源与安全预检约束。
  2. 面对动态插入与移除的障碍物能够稳定 HOLD、重规划并恢复通行，无碰撞且越界/失效保护通过验证。

### 第三阶段：工业设备感知与异常识别（M4）
- **最终要实现的效果**：无人机到达设备观察位姿并悬停稳定后，自动采集相机图像，经过图像质量检查，识别阀门、压力仪表、电气柜并判定正常/异常状态（含置信度与证据图像），严格做到视觉推理与 Ground Truth 隔离。
- **需要开发的实际业务模块**：
  1. 新建 `sky_sentinel_perception`：封装 Underlay `camera_capture_node`（`/camera/capture`），增加图像质量校验（清晰度、曝光、目标可见性）、设备检测与异常分类（阀门泄漏标记、仪表指针超限、电气柜门开/红灯），输出标准化结果（`normal`/`abnormal`/`unknown`/`analysis_failed`）与元数据（时间戳、任务 ID、目标 ID、世界/相机位姿、模型版本）。
  2. 完善 `sky_sentinel_world` 的相机视场与设备异常状态配置联动，供可重复测试。
- **最终验收条件**：
  1. 推理链路代码审计确认零接触 `/sky_sentinel/gt/*` 与 `anomaly_ground_truth.yaml`。
  2. 覆盖全部 6 个工业目标（T1–T6）在正常与异常配置下的自动化识别测试，明确输出准确率、误报率与 `unknown`/`analysis_failed` 降级行为。

### 第四阶段：自主巡检业务闭环（M5）
- **最终要实现的效果**：形成完整的工业巡检任务业务系统——操作员下发巡检任务清单后，系统自动编排多目标顺序巡检、到点对准、悬停拍照、视觉分析、失败重试/跳过策略、异常记录、返航降落与结构化巡检报告归档。
- **需要开发的实际业务模块**：
  1. 扩展 `sky_sentinel_mission`：新增多目标巡检调度器（支持目标清单加载、优先级/路径顺序规划、到点容差与朝向稳定判定）、拍照与识别重试/降级策略、任务中断与安全返航逻辑。
  2. 新增巡检结果归档与报告生成子模块：持久化保存原始图像、带标注证据图、设备位姿、识别结果、异常告警与整场轨迹/地图摘要，生成可读的巡检报告。
- **最终验收条件**：
  1. 端到端自动完成至少 6 个工业设备（阀门、仪表、电气柜）的多目标巡检、异常处理与自主返航降落。
  2. 每次任务自动产出完整、可复现的结构化巡检档案与最终报告。

### 第五阶段：系统集成、全场景验证与最终演示（M6）
- **最终要实现的效果**：提供一键启动的完整工业无人机自主巡检演示系统，在 Gazebo（含可切换顶棚的科幻工业管廊）与 RViz2 中实时呈现三维建图、自主探索、地图交接、动态避障、设备视觉识别、异常告警与任务进度监控，具备长期可维护性和可复现验收基线。
- **需要开发的实际业务模块**：
  1. 统一的系统级 Launch 编排与模式切换（`OBSERVE_ONLY` / `KINEMATIC_DEMO` / `SITL_FULL`）。
  2. 统一的 RViz2 态势面板配置（整合点云、地图、多色轨迹、前沿、目标状态、设备识别告警与任务进度）。
  3. 全链路端到端自动化回归套件与性能/可靠性验收基准（长时 RTF、定位与跟踪误差、巡检成功率）。
- **最终验收条件**：
  1. 连续多轮完整任务演示零人工干预通过（探索 → 地图交接 → 动态避障 → 多设备巡检识别 → 异常记录 → 返航降落 → 报告输出）。
  2. 所有业务能力均通过正式 ROS 2 Package 与标准 launch 运行，文档、配置、测试与源码完全一致。

---

## 十、关于下一步（是否直接进入 M4）的明确架构判断

**结论：当前不应直接进入 M4 工业设备感知开发，必须先执行「第一阶段：核心业务代码归位与架构规范化」，完成后再进入 M4（或按需与第二阶段联动推进）。**

### 判断依据
1. **避免在流沙上盖高楼**：当前 M2/M3 核心业务全在 `scripts/` 中，且 `Mission` 直接继承 `Trial`（429 行巨型节点类），`sky_sentinel_motion_test` 反向依赖 `scripts/`。若现在直接开发 M4，新感知节点将面临“挂在 `scripts/m3/run.py` 下继续写脚本”或“与现有 M2/M3 无法标准通信”的两难境地。
2. **整改窗口可控，不会演变为无底洞**：第一阶段的目标是**搬家、解耦、去死配置、立接口**，**不重写任何已验证算法（FUEL / 3D A* / APF / 13 态状态机）**，风险可控且能立即释放 M4–M6 的开发效率。
3. **产品化拐点已到**：M0–M3 已经充分证明了算法可行性，此时正是将“实验脚本集合”收口为“ROS 2 机器人软件系统”的最佳且最低成本时机；越往后拖（叠加视觉、多目标调度、报告归档），重构成本将呈指数级上升。

---

## 十一、Phase 1 架构规范化改造后现状（2026-12-16 更新）

Phase 1 已按本蓝图完成核心业务代码归位、反向依赖消除、配置统一与干净检出验证（详见 `docs/architecture/phase1_refactor_report.md`）。

### 11.1 改造前后关键工程指标对比

| 指标 | Phase 1 前（基线 `f0ac645`） | Phase 1 后（`8f89e06`） |
|---|---|---|
| 正式 ROS 2 Package 数量 | 4 个（M2/M3 无包） | **7 个**（新增 `mapping` / `navigation` / `mission`，`motion_test` 演进为 `motion`） |
| `drone_ws/src/` 代码规模 | 30 文件，5,791 行（49.1%） | **60 文件，8,687 行（64.6%）** |
| `scripts/` 代码规模 | 61 文件，6,013 行（50.9%） | **61 文件，4,766 行（35.4%，含薄兼容转发）** |
| 正式包内 `sys.path` 反向注入 | 存在（`common.py` 强注入 `scripts/`） | **0 处**（干净检出自动扫描通过） |
| 死配置与 `sensor_z_offset` 漂移 | `motion_test_default.yaml`、`mode_a_tunnel.yaml` 未加载；0.14 vs 0.16 混用 | `motion.launch.py`、`mode_a_exploration.launch.py`、`mapping.launch.py` 全部加载正式 YAML，显式区分 `lidar_to_imu_z_offset=0.14` 与 `lidar_to_base_z_offset=0.16` |
| 自动化单元测试回归 | 112 项（含 54 项验收基线） | **119 / 119 项通过**（54 项基线零回归 + 7 项 Phase 1 架构测试） |
| M2 固定地图规划回归 | `tunnel.bt` & `aligned.bt` 8/8 | **`tunnel.bt` 8/8 PASS，`aligned.bt` 8/8 PASS** |
| 独立干净检出 7 包构建 | 未验证 | **17.5 s 全量 7 包构建通过，7/7 可被 `ros2 pkg list` 发现** |
