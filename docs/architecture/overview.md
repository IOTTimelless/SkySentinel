# SkySentinel 系统总体架构

> 本文是 SkySentinel 当前架构的唯一总入口，严格以 `drone_ws/src/` 真实源码为准。详细模块说明见同目录其他 6 份专题文档。

## 1. 系统定位与验证边界

SkySentinel 是基于 **ROS 2 Humble**、**Gazebo Classic 11**、**PX4 SITL v1.14.3**、**Mid-360 LiDAR** 与 **FAST-LIO2** 构建的工业管廊自主巡检无人机 Overlay 软件系统：

- **Underlay（`/workspace/mid360-uav-sim`，只读）**：提供 Gazebo 无人机仿真基础、PX4 SITL、FAST-LIO2、Mode A（FUEL / FrontierFinder / LKH TSP / Kinodynamic A* / B-spline）与 Mode B（OctoMap / `layered_global_planner` / `local_cost_volume_apf` / `camera_capture_node`）。
- **Overlay（`drone_ws/src/`，11 个正式 ROS 2 Package：10 个核心业务/资产包 + `sky_sentinel_gcs_core` C++17 GCS 核心引擎）**：承担业务编排、地图交接、路径版本仲裁、统一运动执行与安全门禁、工业视觉感知、巡检报告与本地 GCS 核心状态/规划引擎。
- **安全与验证边界**：全仓库默认 `enable_real_control: false`，未连接物理无人机、未进行真实硬件飞行验收。2026-12-26 已完成 **PX4 SITL 仿真验收（非真机验收）**，详情见 [L4 PX4 SITL 仿真验收报告](../validation/L4_sitl_acceptance_report.md)。

## 2. 图一：系统总体架构图

```mermaid
flowchart TB
  subgraph ENV["仿真与只读 Underlay (/workspace/mid360-uav-sim)"]
    GZ["Gazebo Classic 11\n(Mid-360 / IMU / RGB Camera)"]
    PX4["PX4 SITL v1.14.3\n+ Micro XRCE-DDS Agent"]
    LIO["FAST-LIO2 (/Odometry, /cloud_registered)"]
    MODEA["Underlay Mode A\n(FUEL / Frontier / LKH TSP / Kino A* / B-spline)"]
    MODEB["Underlay Mode B\n(OctoMap / LayeredGlobalPlanner / Local APF / CameraCapture)"]
  end

  subgraph ASSETS["资产、契约与独立评估层"]
    DESC["sky_sentinel_description\n(URDF/Xacro + 外参权威源)"]
    WORLD["sky_sentinel_world\n(工业管廊 + 6类双态设备模型)"]
    MSGS["sky_sentinel_msgs\n(8 Msg + 6 Srv 类型化契约)"]
    GT["sky_sentinel_gt_plugin\n(50Hz 仿真时间 GT)\n仅离线评估/可视化"]
  end

  subgraph BUSINESS["SkySentinel 核心业务层 (Overlay)"]
    MAP["sky_sentinel_mapping\n(WorldAnchor / 三态体素 / EDT / 快照)"]
    EXP["sky_sentinel_exploration\n(Mode A 监督 / 覆盖率 / 终止策略)"]
    NAV["sky_sentinel_navigation\n(全局规划适配 / 净空校验 / 路径仲裁 / 重规划)"]
    PERC["sky_sentinel_perception\n(质量门禁 / 设备检测 / 状态与异常识别)\n严禁依赖 GT"]
    MISS["sky_sentinel_mission\n(多目标调度 / 单设备生命周期 / 观察对准 / 报告)"]
  end

  subgraph MOTION["sky_sentinel_motion (唯一运动控制与安全门禁)"]
    MCORE["Core + Ports\n(13态 FSM / 5阶段 AbortPhase / SafetyGuard / HealthMonitor / UnifiedPathTracker)"]
    BK_KIN["Backend: KINEMATIC\n(GazeboKinematicDriver)"]
    BK_OBS["Backend: OBSERVE_ONLY\n(MotionNode, 零 /fmu/in/*)"]
    BK_SITL["Backend: PX4_SITL\n(UnifiedSITLMotionNode + PX4ControlAdapter + Preflight)"]
  end

  DESC --> GZ
  WORLD --> GZ
  GZ --> LIO
  GZ -.->|"仅评估/可视化"| GT
  LIO --> MAP
  MODEA <--> EXP
  MAP --> EXP
  MAP --> NAV
  MODEB <--> NAV
  EXP -->|"地图交接"| MISS
  NAV -->|"版本化路径"| MISS
  MISS -->|"InspectDevice.srv"| PERC
  GZ -->|"RGB Image + CameraInfo"| PERC
  MISS -->|"ExecutePath / MotionCommand"| MCORE
  MCORE --> BK_KIN
  MCORE --> BK_OBS
  MCORE --> BK_SITL
  BK_KIN -->|"/set_entity_state"| GZ
  BK_OBS -.->|"只读订阅 /fmu/out/*"| PX4
  BK_SITL <-->|"/fmu/in/* & /fmu/out/*"| PX4
  MSGS -.->|"类型化接口"| MISS
  MSGS -.->|"类型化接口"| PERC
  MSGS -.->|"类型化接口"| MCORE
```

## 3. 核心架构红线

1. **分层调用链**：`Mission → Exploration / Navigation → Mapping → Motion → Backend (Kinematic / Observe-Only / PX4 SITL)`，严禁跨层越权。
2. **Core 零平台依赖**：6 个业务包的 `core/` 层完全独立于 `rclpy`、`px4_msgs`、`gazebo_msgs`，由 `scripts/check_engineering_consistency.py` 与 `tests/phase2/test_architecture_boundaries.py` 自动门禁校验。
3. **Motion 唯一控制源**：`Mission` 不发布 `/planning/pos_cmd` 或 `/fmu/in/*`；`Navigation` 不直接向飞控发控。
4. **Ground Truth 严格隔离**：`sky_sentinel_gt_plugin` 与 `anomaly_ground_truth.yaml` 仅用于离线评分与 RViz2 可视化，严禁进入实时定位、控制或视觉感知推理。

## 4. Web 地面站与统一运行入口

地面站由 `apps/ground_station/frontend`、Python `gateway`、`contracts` 和 SQLite `ArchiveStore` 组成。浏览器通过本地 REST 和 SSE 读取 Gateway 输出的真实 ROS 2 反馈。Gateway 不发布 `/fmu/in/*`，也不绕过 Motion。拍照、录像、Perception 请求、人工复核和报告导出均通过 Gateway 的受限业务接口完成。具体 URL 和数据结构见 [地面站接口](../interfaces/ground_station_api.md)。

`scripts/skysentinel.sh` 是当前完整 KINEMATIC profile 的统一生命周期入口。它加载 `config/runtime/zone_a_exploration.json` 或 `zone_c_inspection.json`，调用已验证的 `gcs2_kinematic_start.py`，并维护实例清单、preflight、Gateway/source readiness、状态和精确停止。`scripts/bringup.sh` 仍然是 ROS 业务组合 Launch，只启动 description、Motion、Perception 和 Mission，不代表 Gazebo、Mapping、Navigation、Gateway 的完整编排。

GCS-3 已在 KINEMATIC 范围内完成浏览器监控、T2→T1 自动巡检、视觉异常、人工复核、媒体归档和报告证据。GCS-4 已验证统一 profile 生命周期、三轮独立启动停止、三轮正式巡检、Zone A 探索与地图交接、独立传感器恢复、Gateway/档案恢复以及 3600 秒综合移动负载。完整的 Zone A 与异常恢复/复核连续浏览器录像，以及生产归档写入中途文件系统故障验证仍待完成。浏览器可见的归档初始化故障恢复已经完成。运行方式与验证边界见 [GCS 文档](../gcs/README.md) 和 [GCS-4 验收报告](../validation/GCS-4_acceptance_report.md)。

## 5. 架构文档导航

- [Package 架构与依赖矩阵](package_architecture.md)
- [运行时数据流与 ROS 2 接口对照表](runtime_dataflow.md)
- [Motion 运动控制完整生命周期](motion_lifecycle.md)
- [Navigation 自主导航生命周期](navigation_lifecycle.md)
- [Mission 巡检任务生命周期](mission_lifecycle.md)
- [关键架构决策记录（ADR）](architecture_decisions.md)

### GCS 探索地图交接

在 GCS 的 A 区探索实例（含 `KINEMATIC` 与 `PX4 SITL`）中，Mode A 报告符合条件的终态后，Navigation 从实时 Mid-360 OctoMap 查找可安全切换的悬停位置。Exploration 请求 Motion 释放外部轨迹。Navigation 确认 Mode A 发布者退出且收到新鲜的独占悬停反馈后，重新采集快照，检查版本、坐标系及包络净空；若当前悬停高度高于认证体素切片最高层，状态机进入 `SETTLING_ALTITUDE`，由 `native_explorer_node` 调用 `/sky_sentinel/motion/execute_path` 自动降回认证高度层（如 `2.43 m → 2.21 m`），完成后再切换至 `READY` 开放路线规划，避免交接后人工下降或触发 `altitude_out_of_range`。参见 [GCS-2 验收](../validation/GCS-2_acceptance_report.md) 与 [L4 PX4 SITL 验收](../validation/L4_sitl_acceptance_report.md)。

### GCS-3 载荷与档案边界

GCS-3 在 `apps/ground_station/gateway/archive_store.py` 提供 SQLite + 内容寻址媒体档案。Gateway 从真实 `/drone/camera/image_raw` 读取新鲜帧，拍照或录像后写入 `MissionRecord`、`InspectionRecord`、`MediaAsset`、`DetectionResult`、`ReviewRecord` 和 `EventRecord`。Gateway 可调用既有 `/sky_sentinel/perception/inspect_device`，但不把期望设备 ID 当作检测结果，也不将 Ground Truth 送入推理。载荷接口与 Motion 控制隔离；当前实时 Gazebo 录像、断流恢复和重启恢复仍需按 GCS-3 报告重新实测。


## GCS 2.1 飞行数据分析路径

场景 Bridge 的真实 ROS 回调将遥测投递到有界写入队列，由 FlightLogs 在正常退出时保存 JSONL 和 SHA-256 索引至既有 ArchiveStore。常驻 Gateway 默认以 `logs/runtime/*/px4_stack/px4/log/*/*.ulg` 发现运行期 ULog，`/api/flight-logs` 采用 `stat` + 魔数头部快速列表与 `COALESCE` 元数据保留，仅在前端选中单个日志时懒加载 `/api/flight-logs/<rel>` 解析字段与曲线（LRU 缓存上限 2 份 `ULog` 对象），避免大量历史 `.ulg` 导致列表接口超时。PX4 ULog 解析依赖 `pyulog`，原始 NED/FRD 语义保留，历史位置可在局部 ENU 回放。日志处理独立于控制链路，参见 [GCS API](../interfaces/ground_station_api.md)。

## 双板 / 外部视觉单源输入与 L4 验证（2026-12-26）

- `sky_sentinel_motion`（`px4_adapter.py`）仅在 `attach_sitl()` 进入 `SITL_CONTROL` 时按需创建 `/fmu/in/{offboard_control_mode,trajectory_setpoint,vehicle_command}` 发布者，`IDLE` 态保持零控制发布者（fail-closed）；QoS 统一为 `BEST_EFFORT / VOLATILE / KEEP_LAST(depth=5)`。
- `scripts/l4_sitl_acceptance.py` 与 `./scripts/run_tests.sh --tier L4` 提供默认 `BLOCKED (exit 4)`、显式 `SKY_SENTINEL_RUN_L4=1` 放行的 PX4 SITL 仿真验收与 ULog 自动化审计闭环。2026-12-26 实测确认 Zone C `PT1–PT5` 闭环 `COMPLETED`（`5/5` 零重试、`returned_home=true`、`final_arming_state=1`）且 Zone A/C ULog 均满足 `neg_dt=0`、`zero_dt=0`、`vision_data_stopped=0`、`dead_reckoning=0.0s`、零空中 reset。
