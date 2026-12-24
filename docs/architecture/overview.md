# SkySentinel 系统总体架构

> 本文是 SkySentinel 当前架构的唯一总入口，严格以 `drone_ws/src/` 真实源码为准。详细模块说明见同目录其他 6 份专题文档。

## 1. 系统定位与验证边界

SkySentinel 是基于 **ROS 2 Humble**、**Gazebo Classic 11**、**PX4 SITL v1.14.3**、**Mid-360 LiDAR** 与 **FAST-LIO2** 构建的工业管廊自主巡检无人机 Overlay 软件系统：

- **Underlay（`/workspace/mid360-uav-sim`，只读）**：提供 Gazebo 无人机仿真基础、PX4 SITL、FAST-LIO2、Mode A（FUEL / FrontierFinder / LKH TSP / Kinodynamic A* / B-spline）与 Mode B（OctoMap / `layered_global_planner` / `local_cost_volume_apf` / `camera_capture_node`）。
- **Overlay（`drone_ws/src/`，10 个正式 ROS 2 Package）**：承担业务编排、地图交接、路径版本仲裁、统一运动执行与安全门禁、工业视觉感知与巡检报告。
- **安全与验证边界**：全仓库默认 `enable_real_control: false`，未连接物理无人机、未进行真实硬件飞行验收。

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

在 GCS 的 KINEMATIC A 区探索实例中，Mode A 报告符合条件的终态后，Navigation 从实时 Mid-360 OctoMap 查找可安全切换的悬停位置。Exploration 请求 Motion 释放外部轨迹。Navigation 确认 Mode A 发布者退出且收到新鲜的独占悬停反馈后，重新采集快照，检查版本、坐标系及包络净空，再开放路线规划。参见 [GCS-2 验收](../validation/GCS-2_acceptance_report.md)。

### GCS-3 载荷与档案边界

GCS-3 在 `apps/ground_station/gateway/archive_store.py` 提供 SQLite + 内容寻址媒体档案。Gateway 从真实 `/drone/camera/image_raw` 读取新鲜帧，拍照或录像后写入 `MissionRecord`、`InspectionRecord`、`MediaAsset`、`DetectionResult`、`ReviewRecord` 和 `EventRecord`。Gateway 可调用既有 `/sky_sentinel/perception/inspect_device`，但不把期望设备 ID 当作检测结果，也不将 Ground Truth 送入推理。载荷接口与 Motion 控制隔离；当前实时 Gazebo 录像、断流恢复和重启恢复仍需按 GCS-3 报告重新实测。


## GCS 2.2 飞行数据分析路径（ULog 标准化）

场景 Bridge 的真实 ROS 回调将遥测投递到有界写入队列，由 `TelemetryRecorder` 经纯 Python `ulog_io.ULogWriter` **直接异步写入标准 PX4 ULog v1 二进制文件（`.ulg`）**，各数据源按独立原始频率落盘（零重采样），并在关闭或崩溃恢复（`.ulg.lock` PID 校验与尾部截断容错）后注册 SHA-256 索引至既有 `ArchiveStore`。SkySentinel 特有数据采用 `ss_*` 双精度主题（原生 ENU/FLU），兼容视图输出语义诚实的 PX4 标准主题（ENU→NED / FLU→FRD，标记 `ss_synthetic_px4_topics=1`，缺失填 `NaN`），离散事件写入 ULog `'L'` 记录；在线链路已彻底移除 JSONL 记录与解析。Frontend 仅消费 `.ulg` 归档数据，支持字段搜索、多变量叠加、完整精度 CSV/JSON/ULog 导出、统计/RMSE 与三维轨迹回放，处理完全独立于控制链路，参见 [GCS API](../interfaces/ground_station_api.md)。
