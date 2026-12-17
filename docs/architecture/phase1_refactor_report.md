# SkySentinel Phase 1 — 核心业务代码归位与架构规范化验收报告

> **历史阶段文档**：本文记录 Phase 1 重构验收基线；当前总体架构唯一入口见 [`overview.md`](overview.md)。

- **完成日期**：2026-12-16
- **改造基线 Commit**：`1a2d10c`（基于历史基线 `f0ac645`）
- **最新业务 Commit**：`8f89e06`（分支 `main`，未 Push）
- **验证容器**：`skysentinel-dev`（ROS 2 Humble，Underlay `/workspace/mid360-uav-sim` 保持只读零修改）

---

## 1. 最终 ROS 2 Package 结构

`drone_ws/src/` 已从原有的 4 个包（5,791 行）收敛并演进为 **7 个职责清晰、无循环依赖的正式 ROS 2 Package（60 个代码文件、8,687 行）**；`sky_sentinel_perception` 按计划留待 M4 建设，未创建空包：

```text
drone_ws/src/
├── sky_sentinel_world/          # [保留] 工业管廊 Gazebo World、设备资产生成器与静态校验
├── sky_sentinel_gt_plugin/      # [保留] 50 Hz 仿真时间 Gazebo Classic WorldPlugin（仅评测/静态锚定）
├── sky_sentinel_mapping/        # [新建] C++ read_tree、静态世界锚定、版本化快照、三态体素/EDT/六层图与公共几何/变换库
├── sky_sentinel_motion/         # [演进] 原 sky_sentinel_motion_test：PX4 适配、13 态 FSM、SafetyGuard、SITL 执行器、LIO-PX4 桥接与运动学仿真后端
├── sky_sentinel_navigation/     # [新建] 3D A* 规划适配、APF 局部避障适配、有界狗腿恢复、前向走廊障碍监测、路径版本仲裁与常驻规划节点
├── sky_sentinel_exploration/    # [净化] Mode A FUEL 适配、覆盖率监督、终止策略与控制隔离（已移出假定位驱动）
└── sky_sentinel_mission/        # [新建] 显式任务生命周期状态机、任务态势可视化与组合式编排节点
```

---

## 2. 各模块实际职责

| Package | 构建类型 | 核心节点 / 插件 / 模块 | 实际业务职责 |
|---|---|---|---|
| `sky_sentinel_world` | `ament_cmake` | 资产生成脚本 + `.world` | 40m×28m×4.5m 工业管廊与 6 类设备（阀门/仪表/电气柜）模型与状态配置 |
| `sky_sentinel_gt_plugin` | `ament_cmake` | `GroundTruthPlugin` | 以仿真时间 50 Hz 发布模型/IMU/LiDAR 真值位姿，不参与控制 |
| `sky_sentinel_mapping` | `ament_cmake` + `ament_cmake_python` | `read_tree` (C++)、`world_anchor_node`、`map_snapshot_node`、`Volume`、`transforms`、`time_align`、`geometry` | 一次性 `world->camera_init` 静态锚定；`.bt` 快照 SHA-256 固化与校验；三态体素图（`0=UNKNOWN, 1=FREE, 2=OCCUPIED`，严禁降级 `UNKNOWN`）、3D EDT 扫掠净空与六层高度图 |
| `sky_sentinel_motion` | `ament_python` | `motion_node`、`lio_px4_bridge_node`、`kinematic_driver_node`、`SITLMissionExecutor`、`SafetyGuard`、`HealthMonitor`、`MotionStateMachine` | 统一运动与安全控制层（默认 `enable_real_control=false`，`MOCK`/`OBSERVE_ONLY`/`SITL_CONTROL` 隔离）；13 态状态机 + 5 阶段 `AbortPhase`；仿真时钟 LIO→PX4 桥接；独立运动学仿真后端 |
| `sky_sentinel_navigation` | `ament_python` | `planning_worker_node`、`LayeredPlannerAdapter`、`run_local_apf_trial`、`recover`、`detect_corridor_obstruction`、`RouteArbitrator` | 复用 Underlay 3D A* 与 APF 算法；路径版本化仲裁、过期结果拒绝、旧路径撤销、球扫掠复核、有界狗腿恢复与无先验走廊障碍检测 |
| `sky_sentinel_exploration` | `ament_python` | `exploration_supervisor` + `mode_a_exploration.launch.py` | 复用 Underlay FUEL 全栈；A–H 区域覆盖率追踪、确定性终止策略与控制源互斥审计 |
| `sky_sentinel_mission` | `ament_python` | `mission_orchestrator_node`、`MissionLifecycle`、`publish_mission_overlay` | 显式生命周期状态机 `IDLE → EXPLORING → MAP_HANDOVER → NAVIGATING → COMPLETED / ABORTED`，支持取消、超时、多目标追踪与态势叠加 |

---

## 3. 核心业务代码迁移情况

| 原 `scripts/` 或旧包位置 | 迁入正式包位置 | 迁移说明 |
|---|---|---|
| `scripts/m2/read_tree.cpp` | `sky_sentinel_mapping/src/read_tree.cpp` | 纳入 `CMakeLists.txt` 自动编译安装至 `lib/sky_sentinel_mapping/read_tree`，不再依赖手工 `build_reader.sh` |
| `scripts/m05_world_math.py`, `scripts/m05_world_anchor.py` | `sky_sentinel_mapping/{world_math,world_anchor_node}.py` | 注册为 `ros2 run sky_sentinel_mapping world_anchor_node` |
| `scripts/m061r1/geometry.py`, `scripts/m061r2/{transforms,time_align}.py` | `sky_sentinel_mapping/{geometry,transforms,time_align}.py` | 成为全仓底层公共库，消除 `sky_sentinel_motion` 的 `sys.path.insert` |
| `scripts/m2/capture.py`, `scripts/m2/navigation.py:Volume` | `sky_sentinel_mapping/{snapshot,volume}.py` | 新增 `/sky_sentinel/mapping/save_snapshot` 服务与增量占据/重置接口 |
| `drone_ws/src/sky_sentinel_motion_test/*` | `sky_sentinel_motion/*` | 演进为正式控制包，`common.py` 零 `sys.path` 依赖 |
| `scripts/m05_time.py`, `scripts/m05_lio_bridge.py` | `sky_sentinel_motion/{dds_time,lio_px4_bridge_node}.py` | 注册为 `ros2 run sky_sentinel_motion lio_px4_bridge_node` |
| `scripts/m061r2/px4_preflight.py`, `scripts/m063_instance.py` | `sky_sentinel_motion/{px4_preflight,sitl_instance}.py` | 收回包内，默认安全策略由 `ament_index_python` 解析 |
| `scripts/m063_run.py`（核心 SITL 循环） | `sky_sentinel_motion/sitl_executor.py` | 抽离 `SITLMissionExecutor`、`verify_single_dds_participant` 与 uORB 同步；`m063_run.py` 仅保留故障注入钩子 |
| `sky_sentinel_exploration/gazebo_kinematic_driver.py` | `sky_sentinel_motion/kinematic_driver_node.py` | 与探索业务解耦，明确归类为运动学仿真后端 |
| `scripts/m2/navigation.py:{Planner,Mission}`, `scripts/m2/scenarios.py:local_trial` | `sky_sentinel_navigation/{global_planner,local_apf}.py` | 复用 Underlay 算法，剥离测试驱动 |
| `scripts/m2r1/recovery.py`, `scripts/m2r1/live.py:Worker`, `scripts/m3/monitor.py` | `sky_sentinel_navigation/{bounded_recovery,planning_worker_node,corridor_monitor,route_arbitrator}.py` | 注册为 `ros2 run sky_sentinel_navigation planning_worker_node`，显式化 `RouteArbitrator` |
| `scripts/m3/view.py`, `scripts/m3/run.py`（生命周期与编排） | `sky_sentinel_mission/{visualizer,lifecycle,mission_orchestrator_node}.py` | 显式生命周期状态机与组合式编排节点，提供 `/sky_sentinel/mission/{cancel,status}` 服务 |

---

## 4. `scripts/` 清理情况

- **代码量下降**：`scripts/` 从 6,013 行下降至 4,766 行（净减 1,247 行业务逻辑），`drone_ws/src/` 跃升至 8,687 行（占比 64.6%）。
- **零反向依赖**：经静态扫描与独立干净检出验证，`drone_ws/src/` 所有 7 个正式包内 **0 处 `sys.path.insert`、0 处 `import` `scripts/`**。
- **兼容性保留**：已迁出的原脚本文件（`m05_world_math.py`、`m05_world_anchor.py`、`m05_time.py`、`m05_lio_bridge.py`、`m061r1/geometry.py`、`m061r2/{transforms,time_align,px4_preflight}.py`、`m063_instance.py`、`m2/{capture,navigation}.py`、`m2r1/recovery.py`、`m3/{monitor,view}.py`）改为极薄兼容转发，确保历史实验/离线评分/故障注入脚本与全部 112 项历史测试无缝运行。
- **合理留存**：`build.sh`、`env.sh`、`m0_5_start.*`、`m062_start.*`、`m1_mode_a_start.*`、数据采集、离线回放、打分、ULog 解析与故障注入脚本按规范保留在 `scripts/`。

---

## 5. 模块依赖关系图

```mermaid
flowchart BT
    WORLD["sky_sentinel_world"]
    GT["sky_sentinel_gt_plugin"]
    MAP["sky_sentinel_mapping<br/>(read_tree, anchor, snapshot, volume, transforms)"]
    EXP["sky_sentinel_exploration<br/>(Mode A FUEL supervisor)"]
    NAV["sky_sentinel_navigation<br/>(3D A*, APF, recovery, arbitrator, monitor)"]
    MOT["sky_sentinel_motion<br/>(PX4 adapter, FSM, guard, bridge, kinematic driver)"]
    MIS["sky_sentinel_mission<br/>(MissionLifecycle, orchestrator, overlay)"]
    UL["Underlay: mid360-uav-sim<br/>(FAST-LIO2, FUEL, my_mission, px4_msgs, lio_px4_bridge)"]

    MAP --> UL
    EXP --> UL
    NAV --> MAP
    NAV --> UL
    MOT --> MAP
    MOT --> UL
    MIS --> MAP
    MIS --> EXP
    MIS --> NAV
    MIS --> MOT
```

---

## 6. Topic / Service / Action 接口图

```mermaid
flowchart LR
    subgraph Mapping["sky_sentinel_mapping"]
        WA["world_anchor_node"]
        MS["map_snapshot_node"]
    end

    subgraph Exploration["sky_sentinel_exploration + Underlay FUEL"]
        ES["exploration_supervisor"]
        FUEL["exploration_node / traj_server"]
    end

    subgraph Navigation["sky_sentinel_navigation + Underlay Mode B"]
        PW["planning_worker_node"]
        APF["local_cost_volume_apf"]
    end

    subgraph Motion["sky_sentinel_motion"]
        MN["motion_node"]
        LB["lio_px4_bridge_node"]
        KD["kinematic_driver_node"]
    end

    subgraph Mission["sky_sentinel_mission"]
        MO["mission_orchestrator_node"]
    end

    WA -- "/tf_static (world->camera_init)" --> MN
    MS <-- "Srv: /octomap_binary" --> OCTO["octomap_server_node"]
    MO <-- "Srv: /sky_sentinel/mapping/save_snapshot" --> MS
    ES -- "Topic: /move_base_simple/goal" --> FUEL
    ES -- "Topic: /sky_sentinel/mode_a/status" --> MO
    FUEL -- "Topic: /planning/pos_cmd" --> KD
    PW <-- "Topics: /r1/request & /r1/candidate" --> MO
    MO -- "Topic: /layered_path" --> APF
    APF -- "Topic: /mode_b/local_cost_points" --> MO
    LB -- "Topic: /fmu/in/vehicle_visual_odometry" --> PX4["PX4 SITL"]
    MN <-- "Topics: /fmu/out/* & gated /fmu/in/*" --> PX4
    MO <-- "Srvs: /sky_sentinel/mission/{cancel,status}" --> CLI["Operator / Harness"]
    MO -- "Topics: /sky_sentinel/mission/state & /m3/view" --> RVIZ["RViz2"]
```

---

## 7. Underlay 复用情况

Underlay `/data/workspace/mid360-uav-sim` 保持 **100% 只读零修改**，所有原有成熟算法均继续复用，未重复实现：
- **Mode A**：继续通过 `sky_sentinel_exploration/launch/mode_a_exploration.launch.py` 直接启动并复用 Underlay 的 `fuel_input_bridge`、`waypoint_generator`、`exploration_node`（SDFMap + FrontierFinder + LKH TSP + Kinodynamic A* + B-spline + FastExplorationFSM）与 `traj_server`。
- **Mode B**：继续通过 `sky_sentinel_navigation` 封装复用 Underlay 的 `LayeredGlobalPlanner`（3D A*）、`LocalCostVolumeAPF`（APF 局部避障）与 `GlobalReplanManager`；通过 `sky_sentinel_motion/lio_px4_bridge_node.py` 继承复用 `LioPx4Bridge`；通过系统 `octomap_server_node` 提供 `/octomap_binary`。

---

## 8. 配置统一与 `sensor_z_offset` 溯源结论

通过核查 Underlay `iris_mid360.sdf`（L584–585, L655–656）与 `m0_5_start.py:lidar_imu_offset()`，彻底查明了 `0.14 m` 与 `0.16 m` 差异的物理根源：
- `base_link`（模型原点）：`z = 0.00 m`
- `ros_imu_link`（FAST-LIO2 `/Odometry` 的 `body` 参考点）：`z = 0.02 m`
- `mid360_link`（Mid-360 LiDAR 安装位置）：`z = 0.16 m`

因此两者对应**不同参考点**，不可简单覆盖：
- `lidar_to_imu_z_offset = 0.16 - 0.02 = 0.14 m`（用于 FAST-LIO2 / SITL 链路）
- `lidar_to_base_z_offset = 0.16 - 0.00 = 0.16 m`（用于 `kinematic_driver_node` 运动学后端）

现已在各包正式配置文件中显式区分并真正接入 launch 加载：
- `sky_sentinel_mapping/config/mapping_default.yaml` → 由 `mapping.launch.py` 加载
- `sky_sentinel_motion/config/motion_default.yaml` → 由 `motion.launch.py` 加载
- `sky_sentinel_exploration/config/mode_a_tunnel.yaml` → 由 `mode_a_exploration.launch.py` 解析并作为唯一默认值来源
- `sky_sentinel_navigation/config/navigation_default.yaml` → 由 `navigation.launch.py` 加载
- `sky_sentinel_mission/config/mission_default.yaml` → 由 `mission.launch.py` 加载

---

## 9. 测试与回归结果

### 9.1 全量单元测试（119 / 119 通过，54 项历史基线零回归）

| 测试集 | 用例数 | 结果 | 说明 |
|---|---:|---|---|
| `tests/`（M0.5 基础链路） | 21 | **PASS** | 含 `world_anchor` 与 `dds_time` 回归 |
| `tests/m061r1/` | 14 | **PASS** | 含 SDF 几何包络测试 |
| `tests/m061r2/` | 18 | **PASS** | 坐标变换、时间对齐、PX4 预检、GT 插件 |
| `tests/m062/`（基线 27 项） | 27 | **PASS** | `sky_sentinel_motion` 适配、状态机、健康监测、安全守卫、OBSERVE_ONLY 节点 |
| `tests/m063/` | 5 | **PASS** | SITL 会话隔离与反馈校验 |
| `tests/m1/`（基线 12 项） | 12 | **PASS** | Mode A 探索监督、覆盖率、终止与控制隔离 |
| `tests/m2/`（基线 2 项） | 2 | **PASS** | 三态体素与路径验证 |
| `tests/m2r1/`（基线 2 项） | 2 | **PASS** | 几何与局部恢复 |
| `tests/m3/`（基线 11 项） | 11 | **PASS** | 探索交接、障碍感知、版本拒绝与取消 |
| `tests/phase1/`（新增 7 项） | 7 | **PASS** | `mapping` 三态与 `read_tree`、`navigation` 仲裁与恢复、`mission` 生命周期与 `mode_a_tunnel.yaml` 加载 |
| **合计** | **119** | **119 / 119 PASS** | **54/54 历史验收基线全部通过** |

### 9.2 M2 固定地图 8/8 规划回归

- `docs/validation/m2/tunnel.bt`：**8 / 8 PASS**（`simple`, `branch`, `low_endpoint`, `vertical`, `unreachable`, `waypoints`, `local_detour`, `obstruction`）
- `docs/validation/m2r1/aligned.bt`：**8 / 8 PASS**

### 9.3 独立干净检出构建验证

在 `/tmp/skysentinel_clean_verify` 通过 `git clone --no-hardlinks` 独立检出并执行干净构建：
- 静态检查：`drone_ws/src/` 正式包内 **0 处 `sys.path` 注入**。
- `colcon build --symlink-install`：**7 个包全部构建通过**（耗时 17.5 s），无需手工 `build_reader.sh` 或历史 `/tmp` 文件。
- `ros2 pkg list | grep '^sky_sentinel_'`：**全部 7 个包均可被正常发现**。
- 干净检出内 54 项基线 + 7 项 Phase 1 单元测试（共 61 项）：**61 / 61 PASS**。

### 9.4 M3 限定 A 区完整运动学闭环复验（含双障碍注入）

执行 `/workspace/SkySentinel/scripts/m3/run.sh /workspace/SkySentinel/logs/phase1_m3_reverify --inject` 并调用 `scripts/m3/audit.py` 审计（使用正式包 `sky_sentinel_motion/kinematic_driver_node`、`sky_sentinel_navigation/planning_worker_node`、`sky_sentinel_mission.lifecycle` 与 `sky_sentinel_mapping`）：
- **运行结果**：进程正常完成，退出码 `0`。
  - 探索耗时 `9.04 s`，交接覆盖率 `96.11%`，地图交接耗时 `1.53 s`，总耗时 `118.98 s`。
  - 完整走完 `IDLE → EXPLORING → MAP_HANDOVER → NAVIGATING → COMPLETED`，3 个目标（A1/A2/A3）全部到达确认，两次动态障碍分别通过 `LOCAL RECOVERY` 与 `GLOBAL` 3D A* 重规划安全绕行。
- **九项合规审计**：`exploration=True`, `versions=True`, `snapshot=True`, `arrivals=True`, `swept=True`（最小净空 `0.047 m`）, `tracking=True`, `obstacle=True`, `ownership=True`（`0 → 1`）, `hold=False`。
  - **透明披露 `hold=False` 原因**：`old_commands=0` 且两次撤销 `nonhold=0`；第二次撤销 `drift=0.0 m`，但第一次撤销在发出 HOLD 指令到 20 Hz 运动学驱动下一帧之间出现 `drift=0.010 m`（1 厘米，超出 `< 1e-6` 的严格零漂移阈值）。该现象为运动学步进异步时序残余，未引发碰撞或过期指令，已作为后续优化项如实记录。

---

## 10. Git Commit 记录（均仅限本地，未 Push）

| Commit | 类型与说明 |
|---|---|
| `1a2d10c` | `docs(architecture): add SkySentinel software architecture audit and roadmap` |
| `9d5ef06` | `feat(mapping): add sky_sentinel_mapping package and migrate core map/anchor modules` |
| `4f26bff` | `refactor(motion): evolve sky_sentinel_motion and remove reverse script dependencies` |
| `fd82253` | `feat(navigation): add sky_sentinel_navigation package and migrate planning/APF/recovery modules` |
| `582610e` | `feat(mission): add sky_sentinel_mission package and purify sky_sentinel_exploration` |
| `8f89e06` | `fix(mission): wait for planning worker candidate publisher before route dispatch` |

---

## 11. 尚未解决的问题（留待后续阶段）

1. **双轨运行栈合并（Phase 2 目标）**：M1/M2/M3 目前仍运行在 `sky_sentinel_motion/kinematic_driver_node` 运动学后端，尚未与 `PX4 SITL + FAST-LIO2` 真实动力学飞行闭环合并；M0.6.3 的移动中失效保护仍需专项验证。
2. **进程内同步适配器向纯异步 ROS 2 Action 演进（Phase 2 目标）**：`sky_sentinel_navigation` 中对 Underlay `LayeredGlobalPlanner` / `LocalCostVolumeAPF` 仍采用同步回调适配以保证与历史验证基线一致，后续可进一步演进为强类型 ROS 2 Action 接口（替代 `/r1/request` JSON 字符串）。
3. **动态障碍移除清图与首次撤销 1 cm 步进残余**：`Volume.apply_occupied_keys` 目前只增不减；M3 端到端闭环首次撤销存在 1 cm 运动学步进残余。
4. **M4 视觉感知与 M5/M6 巡检闭环**：`sky_sentinel_perception` 与多目标拍照/识别/报告归档留待下一阶段开发。
