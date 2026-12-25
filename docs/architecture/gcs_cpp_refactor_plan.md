# SkySentinel GCS C++17 架构重构与迁移方案

> **适用范围**：SkySentinel 地面站后端（`apps/ground_station/`）、运行时生命周期管理（`scripts/`、`start.sh`、`stop.sh`、`config/runtime/`）与 ROS 2 Humble + PX4 uXRCE-DDS 交互边界。  
> **参考蓝本**：`unmanned_ground_control_studio` 的 C++17 三层架构（`gcs_core -> common_features -> product`），去除 Qt5/QML 与 MAVLink 字节流抽象，适配 SkySentinel 的 Web 前端 + ROS 2 Humble + PX4 uXRCE-DDS 技术栈。  
> **架构红线**（依据 `AGENTS.md`）：`Mission -> Navigation -> Motion -> PX4/Gazebo` 单向控制流；`sky_sentinel_motion` 为唯一 `/fmu/in/*` 与 `/planning/pos_cmd` 控制权与 `SafetyGuard` 归属方；GCS 严禁直接发布飞控指令或旁路安全护栏；`enable_real_control` 默认保持 `false`（fail-closed）。

---

## 1. 现状架构审计与具体缺陷

### 1.1 代码规模与现状分布

1. **地面站 Gateway 与契约（`apps/ground_station/`，共 2,860 行）**：
   - `contracts/gcs_state.schema.json`（1 行，JSON Schema 2020-12，`schema_version="gcs.state.v1"`）：定义 `gateway{mode,source}`、`sources` 必填字段及 `motion`、`odom`、`pointcloud`、`camera`、`mission`、`health`、`map_slice` 可选字段。
   - `gateway/gateway.py`（1,540 行）：单体巨石文件，集中了 `GatewayNode(BaseNode)`（14 个 ROS 2 订阅、6 个 Service 客户端、TF2 `Buffer`+`TransformListener`、图谱自省 `count_publishers`/`get_publishers_info_by_topic`）、`Handler(BaseHTTPRequestHandler)`（18+ GET / 11 POST + `/events` SSE + 静态资源）、`snapshot()`、`reset_live_state()`、`runtime_status()`、`validate_runtime_control_payload()`、`_proxy_request()` 与 `main()`。
   - 周边服务模块：`gateway/archive_store.py`（350 行，`ArchiveStore` SQLite WAL + `sha256` 媒体落盘）、`gateway/media_service.py`（257 行，`MediaRecorder` 与视觉归档）、`gateway/health.py`（196 行，`IntegrityScanCache` 与健康聚合）、`gateway/flightlog/store.py`（174 行，`NativeUlogStore` 基于 `pyulog.ULog`）、`gateway/flightlog/service.py`（40 行，`FlightLogService`）、`gateway/flightlog/archive.py`（34 行，`FlightLogArchive`）、`gateway/flightlog/__init__.py`（5 行）、`gateway/diagnostics_service.py`（106 行，`WatchdogRule`）、`gateway/context.py`（104 行，`GatewayContext`）、`gateway/control_policy.py`（53 行，`ControlPolicy`）。
2. **ROS 2 包（`drone_ws/src/`，共 10 个正式包）**：
   - 接口与资产包：`sky_sentinel_msgs`（CMake `rosidl_generate_interfaces`，8 Msg / 6 Srv / 4 Action）、`sky_sentinel_description`、`sky_sentinel_world`。
   - C++ 插件与工具：`sky_sentinel_gt_plugin`（`sky_sentinel::GroundTruthPlugin`，`gazebo::WorldPlugin`）、`sky_sentinel_mapping`（混合 C++/Python：`src/read_tree.cpp` + GTest `test_read_tree`，Python 节点 `WorldAnchor` / `MapSnapshotNode` / `SensorRayFilter`）。
   - Python 业务节点：`sky_sentinel_exploration`（`ModeAExplorationSupervisor`）、`sky_sentinel_navigation`（`RoutePlannerNode`、`PlanningWorkerNode`）、`sky_sentinel_motion`（`MotionNode`、`UnifiedSITLMotionNode`、`px4_adapter.py`、`SimBridge`、`GazeboKinematicDriver`）、`sky_sentinel_perception`（`SkySentinelPerceptionNode`）、`sky_sentinel_mission`（`InspectionMissionNode`）。上述包内部 `core/` 目录均已做到零 `rclpy` 依赖，但均运行在 Python `rclpy` 进程下。

### 1.2 并发与锁模型缺陷

| 缺陷类别 | 位置 | 具体表现与风险 |
|---|---|---|
| **SQLite 无锁并发访问** | `gateway/flightlog/archive.py` (`FlightLogArchive`) | 使用 `sqlite3.connect(..., check_same_thread=False)`，但在 `ThreadingHTTPServer` 多线程请求下**完全无互斥锁**，存在并发写入损坏或 `OperationalError` 风险（对比 `ArchiveStore._lock` 有 `RLock`）。 |
| **锁与条件变量分离** | `gateway/gateway.py` (`lock` vs `_sse_cond`) | 全局 `lock = threading.RLock()` 与 `_sse_cond = threading.Condition()` 相互独立；且 `record()` 更新遥测后**不调用** `_notify_sse()`，仅在 `reset_live_state` / `map_layers` / 运行时回调时唤醒，导致 SSE 客户端依赖 250ms 超时轮询。 |
| **ROS 回调线程阻塞与忙等** | `gateway/gateway.py` (`_call_service()`, `cloud()`, `map_slice()`) | `_call_service()` 使用 `time.sleep(0.02)` 忙等 `future.done()`；`PointCloud2` TF2 四元数逐点变换与降采样、`OccupancyGrid` 占据栅格索引在 Python 回调中执行，受 GIL 制约且阻塞状态更新。 |
| **线程模型碎片化** | `gateway.py` / `MediaRecorder` / `InspectionMissionNode` | `ThreadingHTTPServer` 为每个 HTTP/SSE 连接派生线程；`MediaRecorder.run()` 以 20ms 轮询 `get_frame()`；`InspectionMissionNode` 每次触发任务派生非守护 `Thread(name='sky_sentinel_mission_worker', daemon=False)`，缺乏统一的任务取消与优雅退出屏障。 |

### 1.3 逻辑重复、契约漂移与越界业务耦合

1. **死模块与健康评估重复**：`gateway/context.py`（`GatewayContext`、`error_envelope`）和 `gateway/diagnostics_service.py`（`evaluate_watchdog`）**未被 `gateway.py` 导入**。`gateway.py` 仍使用模块级全局变量，导致健康检查与超时判定逻辑在 `gateway.py:snapshot()`、`gateway/health.py`、`gateway/diagnostics_service.py` 三处重复实现。
2. **State Schema 严重漂移**：`gateway.py` 实际输出 13+ 个未在 `contracts/gcs_state.schema.json` 中声明的键（`trajectory`、`world_trajectory`、`map_layers_meta`、`mission_state`、`mission_request`、`exploration`、`map_handover`、`perception_result`、`clock`、`imu`、`mission_targets`、`recording`、`runtime`、`mode`）。
3. **本应属于 C++ 核心或 ROS 节点的业务逻辑滞留在 Python Gateway**：
   - **多段航线规划与认证**（`plan_path()`、`path()`、`_plan_leg()`）：在 HTTP 层迭代调用 `PlanRoute`，维护带 30s TTL 的 `pending_plan` 状态、起点/版本/地图修订号校验，并硬编码 `max_speed_mps=0.4`、`yaw_rate_radps=0.8`。
   - **控制状态机与控制权仲裁**（`motion_feedback()`、`command()`、`exploration_control()`）：在 Gateway 内检查 `EXTERNAL_TRAJ`、`READY_HOVER`、`traj_server` 发布者数量及 `ENABLE/DISABLE_EXTERNAL_TRAJ` 握手，甚至在 `exploration()` 订阅回调内直接触发自动禁用外部轨迹。
   - **任务清单磁盘改写**（`mission_control()`）：直接修改 `GCS_RUN_DIR` 下的 YAML 文件，注入 `home_pose` 与 `cruise_speed_mps=0.4`。
   - **感知-任务关联与自动归档**（`perception_result()`、`mission_msg()`）：在 ROS 订阅回调内完成设备巡检绑定与终态归档触发。

### 1.4 运行时与场景切换缺陷

1. **`aws_warehouse` 场景参数在 SITL 中被忽略**：`scripts/m0_5_start.py:148`（`render_world`）硬编码 `sky_sentinel_utility_tunnel_world.world`，忽略 `config/runtime/aws_warehouse.json` 中的 `world_file` 与 `models_dir`；`scripts/sitl_runtime.py:118` 启动 `mode_a_exploration.launch.py` 时忽略 `explore_bounds_local` 与 `world_anchor`。
2. **`ltu_cave` 接入断裂**：已存在于 `config/runtime/ltu_cave.json` 与 `skysentinel_runtime.py` 的 `ALLOWED_PROFILES`，但被 `start.sh`（`--profile` case 分支）与 `sitl_runtime.py`（`--profile` `choices=`）拒绝。
3. **`KINEMATIC` 死分支与测试脚本漂移**：commit `8a3949a8` 已将所有场景统一至 `SITL_CONTROL`（`RuntimeManager.validate_mode()` 强制归一化，`start.sh:41,71` 静默覆盖 `--mode`），`gcs2_kinematic_start.py` 已不可达；但 `scripts/run_tests.sh:304` 仍发送 `"mode": "KINEMATIC"`，且 `run_tests.sh:76` 引用了不存在的 `tests/p5/test_evaluate_system_metrics.py`。
4. **全局 M0.5 单例锁与进程误杀风险**：`m0_5_start.py` 使用全局 `/tmp/skysentinel-m05-<uid>/supervisor.json` 并扫描全系统 `/proc` 判定 `BLOCKED`（`gzserver`、`px4`），无法支持隔离并发仿真，且 `sitl_runtime.py` 12s `SIGTERM` 窗口期残留子进程会导致后续启动永久卡死。`start.sh:168` 在 `GCS_PORT` 被占用时无差别查杀匹配 `apps/ground_station/gateway/gateway.py` 的进程，未区分 `--role resident` 与 `--role bridge`，也未先清理 `logs/runtime/instance.json`。
5. **分段超时与 `ERROR` 粘滞**：`_do_start()` 先等待最长 210s 的 `sitl_ready.json`，再等待 60s（`_ready_timeout_s`）的 ROS 源就绪；进入 `ERROR` 后状态粘滞，必须等待显式 `START`/`SWITCH`/`STOP` 才清除。

---

## 2. 目标分层架构（C++17 三层模型）

借鉴 `unmanned_ground_control_studio` 的单向依赖原则，在 SkySentinel 中建立 `gcs_core` + `gcs_common_features` + `gcs_product`（`skysentinel_gcs`）三层 C++17 静态/共享库体系（通过 CMake `target_link_libraries` 强制单向依赖，**零 Qt/QML 依赖、零 MAVLink 字节流抽象**）：

```mermaid
flowchart TB
    subgraph Web["Web 前端 (React/Vanilla JS + SSE/WebSocket/HTTP)"]
        UI["Telemetry / Map / Route / Mission / FlightLog UI"]
    end

    subgraph PythonAdapter["Python Gateway Adapter (HTTP/SSE + SQLite + ULog + Process Supervisor)"]
        HTTP["HTTP/SSE Server & Static Assets"]
        RuntimeSup["RuntimeManager / Process Supervisor"]
        Persist["ArchiveStore (SQLite) & FlightLogService (pyulog)"]
    end

    subgraph CppProduct["Tier 3: skysentinel_gcs (Product Layer)"]
        App["Application (2-Phase DI & Lifecycle)"]
        LocalAPI["LocalApiServer (Unix Socket / Loopback gRPC or HTTP+JSON)"]
        Bridge["ROS2Bridge (rclcpp Node + Isolated Executors + TF2)"]
    end

    subgraph CppCommon["Tier 2: gcs_common_features (Domain Features)"]
        Vehicle["VehicleModel (Pure State)"]
        Flight["FlightManager (Motion/Control Arbitration)"]
        Route["RoutePlanningManager (Multi-leg Plan & Certify)"]
        Mission["MissionManager (Manifest & Inspection Lifecycle)"]
    end

    subgraph CppCore["Tier 1: gcs_core (Pure C++17 Infrastructure)"]
        Toolbox["Toolbox / Tool (std::type_index DI)"]
        State["StateStore (Snapshot & Schema Validator)"]
        Cmd["CommandDispatcher (State Machine + Audit)"]
        Bus["EventBus (Typed In-Process Pub/Sub)"]
        Log["LogManager (Ring Buffer + Audit)"]
        Health["HealthMonitor (Watchdog & Alerts)"]
        Cfg["ConfigManager (JSON/YAML Profile Loader)"]
    end

    UI <-->|HTTP/SSE| HTTP
    HTTP <-->|Loopback IPC| LocalAPI
    HTTP --> Persist
    HTTP --> RuntimeSup
    App --> LocalAPI
    App --> Bridge
    LocalAPI --> Flight
    LocalAPI --> Route
    LocalAPI --> Mission
    LocalAPI --> State
    Bridge --> Vehicle
    Bridge --> Health
    Bridge --> Cmd
    Flight --> Cmd
    Route --> Cmd
    Mission --> Cmd
    Vehicle --> State
    CppProduct --> CppCommon
    CppCommon --> CppCore
```

### 2.1 分层职责与关键设计取舍

1. **Tier 1 — `gcs_core`（纯 C++17 基础设施，零 ROS 2 / HTTP 依赖）**：
   - **2-Phase DI 容器（`Toolbox` / `Tool`）**：替代 UGCS 的 `QGCToolbox`（`qobject_cast`）与未启用的 `ILifeCycle`。使用 `std::type_index` 注册与获取工具实例，严格执行 `Stage 1: 构造注册 -> Stage 2: wire(Toolbox&) -> Stage 3: start() -> Stage 4: stop()`。
   - **类型安全 `EventBus`**：使用 `std::mutex` + `std::type_index` 分发不可变事件结构体（替代 `QVariant` + `QMutex`）。
   - **`CommandDispatcher` 安全闭环**：实现显式状态机 `Idle -> PendingConfirm -> Sending -> Sent -> Executing -> {Completed, Failed, Timeout, Rejected, Cancelled}`，内置超时重试、幂等键、与 `LogManager` 强绑定的审计日志。
   - **`StateStore` 唯一状态真源**：维护线程安全的车辆与任务快照，内置 `gcs.state.v1` 契约校验与版本化增量通知（取代 `gateway.py` 中散落的 `state`、`camera_frame`、`map_layers_cache` 三个全局变量）。
   - **`HealthMonitor`**：合并原 `snapshot()`、`health.py` 与 `diagnostics_service.py` 的三套健康/新鲜度逻辑，基于 `WatchdogRule` 统一输出 `system_state` 与带自动恢复的 `(vehicle_id, alert_type)` 告警队列。
2. **Tier 2 — `gcs_common_features`（领域业务层，依赖 `gcs_core` 与 `sky_sentinel_msgs` 接口类型，不直接持有 `rclcpp::Node`）**：
   - **`VehicleModel`**：纯状态持有者（位姿、里程计、电池/PX4 状态、轨迹历史、感知结果），严禁在内部发起任何 DDS/ROS I/O。
   - **`FlightManager`**：收编原 `gateway.py` 中的 `command()`、`exploration_control()`、`motion_feedback()` 状态机与 `ENABLE/DISABLE_EXTERNAL_TRAJ` 握手仲裁，通过 `CommandDispatcher` 下发 `/sky_sentinel/motion/command` 与 `/sky_sentinel/mode_a/command`。
   - **`RoutePlanningManager`**：收编原 `plan_path()`、`_plan_leg()`、`path()` 与 30s TTL `pending_plan` 认证逻辑，在 C++ 中完成多段航线验证并下发 `/sky_sentinel/motion/execute_path`。
   - **`MissionManager`**：收编任务清单参数化（不再改写磁盘 YAML，改为内存构造 `TriggerMission` 请求）、设备巡检状态关联与任务生命周期跟踪。
3. **Tier 3 — `skysentinel_gcs`（产品与运行时宿主层）**：
   - **`ROS2Bridge`**：封装唯一 `rclcpp::Node`（`skysentinel_gcs_bridge`），按数据频率与 CPU 开销隔离 `CallbackGroup`（高频控制/状态 vs 低频 `PointCloud2` TF2 变换降采样与 `Image` 帧提取）。直接对接 ROS 2 Humble Topic/Service 与 TF2，**不复刻 MAVLink `LinkManager` / `MAVLinkMessageRouter`**。
   - **`LocalApiServer`**：向 Python Gateway Adapter 暴露本地进程间接口（Unix Domain Socket 或 Loopback HTTP+JSON），提供统一状态快照、增量事件流与控制指令入口。

---

## 3. 新旧模块映射表

| 目标模块 | 所属层级 | 替代/收编的旧模块与符号 | 核心职责与接口变更 |
|---|---|---|---|
| `Application` | `skysentinel_gcs` | `gateway.py:main()`、UGCS `QGCApplication` | 负责进程信号处理（`SIGINT`/`SIGTERM`）、4 阶段生命周期调度与优雅停机；替代 `gateway.py` 杂乱的全局初始化。 |
| `Toolbox` | `gcs_core` | `gateway/context.py:GatewayContext`（未接入）、UGCS `QGCToolbox` | 基于 `std::type_index` 的类型安全 DI 容器，管理所有 `Tool` 生命周期，消除全局变量。 |
| `StateStore` | `gcs_core` | `gateway.py:state` / `record()` / `snapshot()` / `reset_live_state()` | 线程安全（`std::shared_mutex`）的规范化状态快照中心；同步更新 `contracts/gcs_state.schema.json` 至 `gcs.state.v2`，消除 13+ 漂移字段。 |
| `CommandDispatcher` | `gcs_core` | `gateway.py:_call_service()`、`control_lock`、`ControlPolicy` | 异步 ROS 2 Service/Action 状态机（替代 `time.sleep(0.02)` 忙等），强制经过 `ControlPolicy` 校验并写入审计日志。 |
| `EventBus` | `gcs_core` | `gateway.py:_sse_cond`、手动 `_notify_sse()` | 进程内强类型发布/订阅总线；任何 `StateStore` 关键变更自动触发事件推送，修复 `record()` 不唤醒推送的缺陷。 |
| `LogManager` | `gcs_core` | `gateway.py` 零散 `logging` | 环形内存缓冲区 + 结构化命令/状态审计日志，供 `LocalApiServer` 查询与异常回溯。 |
| `HealthMonitor` | `gcs_core` | `gateway.py:snapshot()`、`health.py`、`diagnostics_service.py` | 统一三处重复的健康/超时/TF2 探活逻辑，输出 `required_sources`、`required_services` 与 `WatchdogRule` 告警。 |
| `ConfigManager` | `gcs_core` | `gateway.py` 环境变量、`skysentinel_runtime.py` profile 加载 | 统一解析 `config/runtime/*.json`、`world_anchor`、`explore_bounds_local` 与参数校验（fail-closed）。 |
| `VehicleModel` | `gcs_common_features` | `gateway.py:state["odom"]` / `motion` / `imu` / `trajectory` | 纯内存飞行器状态模型（含位姿、TF 状态、运动模式），零 I/O 副作用。 |
| `FlightManager` | `gcs_common_features` | `gateway.py:command()`、`exploration_control()`、`motion_feedback()` | 集中管理飞控起飞/降落/悬停/模式切换与外部轨迹控制权仲裁，移除订阅回调内的隐式状态突变。 |
| `RoutePlanningManager` | `gcs_common_features` | `gateway.py:plan_path()`、`path()`、`_plan_leg()`、`pending_plan` | C++ 多段航线规划、地图版本/起点一致性认证与执行调度。 |
| `MissionManager` | `gcs_common_features` | `gateway.py:mission_control()`、`mission_msg()`、`perception_result()` | 内存构造任务目标与参数（停止磁盘 YAML 覆写），关联感知结果与巡检归档事件。 |
| `ROS2Bridge` | `skysentinel_gcs` | `gateway.py:GatewayNode`（14 Subs, 6 Clients, TF2） | C++17 `rclcpp::Node`，使用多线程执行器 + 独立 `CallbackGroup` 处理 `PointCloud2` TF2 变换与 `OccupancyGrid` 索引。 |
| `LocalApiServer` | `skysentinel_gcs` | `gateway.py` 内部状态读写接口 | 本地 IPC 服务（UDS / Loopback），向 Python Adapter 暴露 `/internal/state`、`/internal/events`、`/internal/command`。 |
| `Python Gateway Adapter` | `apps/ground_station/gateway/` | `gateway.py:Handler`、`_proxy_request()`、`runtime_status()` | 瘦身至 ~400 行：仅保留外部 HTTP/SSE 网关、静态资源、Origin 校验、`RuntimeManager` 代理与流转发。 |
| `ArchiveStore` | `apps/ground_station/gateway/` | `gateway/archive_store.py` | 保留在 Python：SQLite WAL 任务归档、`sha256` 媒体落盘、`MediaRecorder`（JPEG/MP4）与报告导出，消费 `MissionManager` 归档事件。 |
| `FlightLogService` | `apps/ground_station/gateway/` | `gateway/flightlog/{service,store,archive}.py` | 保留在 Python（依赖 `pyulog`），**必须修复 `FlightLogArchive` 缺失 `threading.Lock` 的并发读写缺陷**。 |

---

## 4. 线程与进程所有权模型 + C++/Python/Shell 职责边界

### 4.1 进程拓扑与生命周期所有权

```
[start.sh / stop.sh]  (CLI 入口 & 环境检查)
   │
   ▼
[Python Resident Gateway (gateway.py --role resident)]  (常驻 HTTP:8769 + RuntimeManager)
   ├── 管理子进程组 PGID-1: [Simulation / PX4 SITL / ROS 2 Stack] (sitl_runtime.py -> m0_5_start.py)
   └── 管理子进程组 PGID-2: [C++ skysentinel_gcs_bridge] <--UDS/Loopback--> [Python Bridge Adapter (--role bridge)]
```

- **清理顺序铁律**：切换场景或 `STOP` 时，先向 `skysentinel_gcs_bridge` 与 Python Adapter 发送 `SIGINT`（刷盘录制视频与 SQLite WAL），再终止仿真 PGID，最后清理 `logs/runtime/instance.json`。禁止 `start.sh` 按模糊命令行通配符盲杀其他角色进程。

### 4.2 C++ `skysentinel_gcs_bridge` 内部线程模型

严禁使用 `.detach()`（规避 UGCS `RosRuntime` 析构竞态），所有线程由 `Application` 持有并在停机时 `request_stop()` + `join()`：
1. **Control & Telemetry Executor Thread（`SingleThreadedExecutor` / 高优先级 `CallbackGroup`）**：处理 `/sky_sentinel/motion/status`、`/Odometry`、`/sky_sentinel/mission/*`、`/clock` 及所有 `CommandDispatcher` Service 响应，确保控制指令不被点云阻塞。
2. **Heavy Sensor Executor Thread（独立 `CallbackGroup`）**：专门处理 `/cloud_registered`（TF2 变换 + 体素降采样，4 Hz 节流）、`/sky_sentinel/navigation/map_slice`（栅格索引）与 `/drone/camera/image_raw`（环形缓冲最新帧，按需推送给 `MediaRecorder`）。
3. **Command & Timer Worker Thread**：驱动 `CommandDispatcher` 超时重试、`HealthMonitor` 周期评估（1 Hz）与 `RoutePlanningManager` TTL 清理。
4. **LocalApiServer I/O Thread**：处理来自 Python Adapter 的本地 IPC 请求与事件流推送（由 `EventBus` 条件变量唤醒，零轮询）。

### 4.3 C++ / Python / Shell 职责边界

| 语言层 | 唯一归属职责 | 明确禁止事项 |
|---|---|---|
| **C++17 (`skysentinel_gcs`)** | ROS 2 Humble 节点与 TF2 变换、点云/栅格降采样、遥测聚合与 `StateStore`、`HealthMonitor`、`CommandDispatcher` 状态机、`FlightManager` / `RoutePlanningManager` / `MissionManager` 领域逻辑。 | 不直接解析 ULog 二进制、不直接读写 SQLite 归档库、不直接向公网暴露静态前端或复杂 HTTP 鉴权。 |
| **Python (`apps/ground_station/` & `scripts/`)** | Web HTTP/SSE 网关与静态资源、Origin/Loopback 安全检查、`ArchiveStore`（SQLite + 媒体文件）、`MediaRecorder`（OpenCV 视频编码）、`FlightLogService`（`pyulog`）、`RuntimeManager` 进程编排。 | 不再实现任何航线规划算法、控制权状态机、点云逐点数学变换、YAML 磁盘改写或健康度重复判定。 |
| **Shell (`start.sh`, `stop.sh`, `scripts/skysentinel.sh`, `run_tests.sh`)** | 环境前置校验（`SKY_SENTINEL_UNDERLAY_ROOT`、增量编译触发）、`setsid` 守护启动、L0–L3 测试编排。 | 不再硬编码覆盖 `--mode`、不维护重复的场景白名单（统一从 `config/runtime/*.json` 动态发现）、不使用无差别的 `/proc` 字符串盲杀。 |

---

## 5. 分阶段迁移与回滚策略

| 阶段 | 核心交付物 | 验收门禁（Gate） | 回滚策略 |
|---|---|---|---|
| **Phase 0：契约对齐与止血修复** | 1. 给 `FlightLogArchive` 补齐 `threading.RLock()`。<br>2. 补齐 `contracts/gcs_state.schema.json`（`v1` 兼容或升级 `v2`）并修复 `run_tests.sh` 失效测试路径。<br>3. 修复 `m0_5_start.py` / `sitl_runtime.py` 对 `aws_warehouse` 与 `ltu_cave` 的配置忽略，清理 `KINEMATIC` 死代码。 | `run_tests.sh` L0 + L1 全绿；4 个场景（`zone_c_inspection`、`zone_a_exploration`、`aws_warehouse`、`ltu_cave`）均可正常启停。 | 纯配置与锁修复，可直接 `git revert` 单次提交。 |
| **Phase 1：C++17 `gcs_core` 与只读 `ROS2Bridge` 落地** | 1. 在 `drone_ws/src/` 或 `apps/ground_station/cpp/` 建立 CMake 包，实现 `gcs_core`（`Toolbox`、`StateStore`、`EventBus`、`HealthMonitor`、`LogManager`、`ConfigManager`）与 C++ GTest。<br>2. 实现只读模式 `ROS2Bridge`（14 订阅 + TF2 + 点云/栅格 C++ 降采样）与 `LocalApiServer`。 | C++ GTest 全绿；`LocalApiServer` 输出的 JSON 快照通过 `gcs_state.schema.json` 校验；点云/状态端到端延迟低于原 Python 实现。 | 通过启动开关 `GCS_BACKEND=python`（默认）切换回原 `gateway.py`；C++ 二进制不拦截任何控制链路。 |
| **Phase 2：`gcs_common_features` 与控制链路接管** | 1. 实现 `CommandDispatcher`、`VehicleModel`、`FlightManager`、`RoutePlanningManager`、`MissionManager`。<br>2. Python `gateway.py --role bridge` 切换为薄适配层，所有 `/api/control/*`、`/api/plan/path` 转发至 C++ `LocalApiServer`。 | `run_tests.sh` L2 + L3（SITL 全链路）通过；`enable_real_control=false` 门禁测试通过；验证断链/超时后 `CommandDispatcher` 状态机正确回落。 | 将环境变量 `GCS_BACKEND=python` 切回旧版 `GatewayNode`；保留 `gateway.py` 旧路由一个完整迭代周期后再删除。 |
| **Phase 3：清理与架构固化** | 1. 删除 `gateway.py` 中的 `GatewayNode`、点云/规划/控制状态机及未使用的 `context.py` / `diagnostics_service.py`。<br>2. 在 `scripts/check_engineering_consistency.py` 中加入 C++ 分层依赖检查与 Schema 校验门禁。 | L0–L3 全量测试通过；`gateway.py` 精简至仅剩 HTTP/SSE 适配逻辑（< 500 行）。 | 归档 Phase 2 末的稳定 tag（如 `pre-cpp-cleanup`），必要时整包回退。 |
