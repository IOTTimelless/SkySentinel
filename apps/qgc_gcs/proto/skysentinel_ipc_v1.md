# SkySentinel QGC ↔ ROS 2 Bridge IPC 协议规范（`skysentinel.qgc.ipc.v1`）

本文档定义宿主机 Qt6 QGC 桌面端（`apps/qgc_gcs/custom/`）与容器内独立 ROS 2 Humble 桥接进程（`apps/qgc_gcs/bridge/qgc_ros2_bridge`）之间的强类型本地 IPC 契约。对应的纯 C++17 零外部依赖头文件位于 [`include/skysentinel_ipc/protocol.hpp`](include/skysentinel_ipc/protocol.hpp)。

---

## 1. 传输层与帧格式

- **监听地址**：`127.0.0.1:19450`（仅回环接口，禁止暴露公网）。
- **协议标识**：`skysentinel.qgc.ipc.v1`。
- **帧格式**：UTF-8 编码的 **NDJSON**（Newline-Delimited JSON），每条消息为单行紧凑 JSON 对象，以 `\n`（`0x0A`）结尾；单行最大长度 `4 MiB`（`kMaxNdjsonLineBytes`），足以承载完整 `OccupancyGrid` 切片。
- **消息模式**：遵循 **JSON-RPC 2.0**：
  - **RPC 请求（Client → Server）**：包含 `"jsonrpc": "2.0"`、`"id"`（字符串或整数）、`"method"`、`"params"`。
  - **RPC 响应（Server → Client）**：包含 `"jsonrpc": "2.0"`、相同 `"id"`，以及 `"result"` 或 `"error": {"code", "message", "data": {"error_code"}}`。
  - **推送事件（Server → Client Notification）**：包含 `"jsonrpc": "2.0"`、`"method"`、`"params"`，**不含 `"id"` 字段**。
- **三时间戳对齐**：所有推送事件统一携带 `stamp` 对象：
  ```json
  { "ros_sim_sec": 123.45, "utc_ms": 1735094400123, "monotonic_ms": 9876543 }
  ```

---

## 2. 安全门禁与核心红线

1. **`Motion` 唯一控制源**：Bridge 仅通过正式 ROS 2 服务代理调用 `Motion`/`Mission`/`Navigation`/`Exploration`/`Perception`/`Mapping`，**严禁**创建 `/fmu/in/*`、`/planning/pos_cmd` 发布器或调用 Gazebo `/set_entity_state`。
2. **`enable_real_control = false`**：`hello` 握手与运行态常量强制固定为 `false`（fail-closed）。
3. **三模式硬门禁（以最新 `MotionStatus.backend_mode` 为唯一权威源）**：
   - 当 `backend_mode == "OBSERVE_ONLY"` 或 `backend_mode == "UNKNOWN"` 时，所有写控制 RPC（`motion.command`、`motion.execute_path`、`mission.trigger`、`exploration.command`）必须硬拒绝并返回 `REJECTED_READ_ONLY`（`-32001`）。
   - 当 `MotionStatus` 断流或超过 `1500 ms` 未更新时，所有写控制 RPC 必须拒绝并返回 `STALE_SOURCE`（`-32002`）。
   - 当 `health_ok == false` 时，除 `motion.command(command="ABORT")` 外，写控制 RPC 应拒绝（`REJECTED_READ_ONLY` 或上游 Motion 拒绝）。
4. **源码枚举勘误（强制）**：`sky_sentinel_msgs/srv/MotionCommand` 在 `sitl_motion_node.py` 与 `kinematic_driver` 中的真实悬停命令字为 **`HOVER`**（而非文档旧称 `HOLD`）。协议层与 Bridge 对 `"HOLD"` 必须 fail-closed 拒绝并返回 `INVALID_COMMAND`（`-32602`）。
5. **幂等去重与版本校验**：
   - 写控制 RPC 必须携带非空 `idempotency_key`；Bridge 维护最近 256 条去重窗口，重复 key 返回 `DUPLICATE_IDEMPOTENCY_KEY`（`-32004`）。
   - 携带 `expected_map_version`（非空）的请求若与当前活跃地图切片 `map_version` 不一致，返回 `MAP_VERSION_MISMATCH`（`-32003`）。
6. **Ground Truth 严格隔离**：Bridge 启动时**不订阅** `/sky_sentinel/gt/*`；仅当客户端显式调用 `eval.set_gt_overlay({"enabled": true})` 时按需订阅，且每帧 `eval.gt_pose` 必须携带 `"evaluation_only": true`。

---

## 3. 错误码定义

| 枚举名 | JSON-RPC `code` | 含义与触发条件 |
|---|---|---|
| `OK` | `0` | 成功（仅出现在业务结构体的 `error_code`） |
| `REJECTED_READ_ONLY` | `-32001` | `OBSERVE_ONLY`/`UNKNOWN` 模式或健康检查未通过时拒绝写请求 |
| `STALE_SOURCE` | `-32002` | `MotionStatus` 超过 `1500 ms` 未收到或尚未就绪 |
| `MAP_VERSION_MISMATCH` | `-32003` | 请求的 `expected_map_version` 与当前活跃地图版本不一致 |
| `DUPLICATE_IDEMPOTENCY_KEY` | `-32004` | 幂等键在去重窗口内重复提交 |
| `SERVICE_UNAVAILABLE` | `-32005` | 目标 ROS 2 Service 未上线 |
| `TIMEOUT` | `-32006` | ROS 2 Service 调用超时 |
| `INVALID_COMMAND` | `-32602` | 参数缺失或非法枚举（含误传 `HOLD`） |
| `INTERNAL_ERROR` | `-32603` | Bridge 内部解析或运行时异常 |

---

## 4. 连接握手与心跳看门狗

### 4.1 `hello`（RPC，连接后首条请求）

- **Request**：
  ```json
  {"jsonrpc":"2.0","id":"h1","method":"hello","params":{"client_name":"skysentinel_qgc","client_version":"0.1.0","protocol_version":"skysentinel.qgc.ipc.v1"}}
  ```
- **Response**：
  ```json
  {"jsonrpc":"2.0","id":"h1","result":{"protocol_version":"skysentinel.qgc.ipc.v1","bridge_version":"0.1.0","enable_real_control":false,"gt_overlay_enabled":false,"active_video_source":"RAW","video_stream_uri":"udp://127.0.0.1:5600","video_codec":"H264_RTP","heartbeat_interval_ms":1000,"motion_status_stale_ms":1500}}
  ```

### 4.2 `heartbeat`（双向保活）

- 客户端每 `1000 ms` 发送 `heartbeat` 请求，服务端立即回执当前 `stamp`；超过 `3000 ms` 无响应或断开时，客户端必须立即将连接状态置为 `OFFLINE` / `STALE`，UI 显示 `N/A / offline`，严禁伪造遥测。
  ```json
  {"jsonrpc":"2.0","id":"hb-42","method":"heartbeat","params":{"seq":42,"stamp":{"ros_sim_sec":0.0,"utc_ms":1735094400000,"monotonic_ms":10000}}}
  ```

---

## 5. 服务端高频推送事件（Server → Client Notifications）

| Event `method` | ROS 2 源 Topic | 频率/触发 | 核心字段 |
|---|---|---|---|
| `telemetry.motion_status` | `/sky_sentinel/motion/status` (`MotionStatus`) | ~20 Hz | `stamp`, `frame_id`, `backend_mode`, `motion_state`, `abort_phase`, `armed`, `offboard_active`, `landed`, `failsafe`, `ekf_ev_active`, `health_ok`, `world_pose`, `velocity_world`, `active_goal_id`, `active_path_revision`, `active_waypoint_index`, `total_waypoints`, `goal_status`, `distance_to_goal_m`, `yaw_error_rad`, `detail` |
| `map.slice` | `/sky_sentinel/navigation/map_slice` (`NavigationMapSlice`) | 变更/1–2 Hz | `stamp`, `map_version`, `frame_id`, `resolution_m`, `width`, `height`, `origin` (`Pose3D`), `cells` (`int8[]`: `-1`/`0`/`100`) |
| `mission.summary` | `/sky_sentinel/mission/summary` (`MissionSummary`) | 事件/1 Hz | `stamp`, `mission_id`, `mission_state`, `mission_start_time`, `mission_end_time`, `total_devices`, `completed_devices`, `abnormal_devices`, `failed_devices`, `skipped_devices`, `inspection_duration`, `report_json_path`, `report_markdown_path`, `records[]` |
| `exploration.status` | `/sky_sentinel/mode_a/status` (`std_msgs/String`) | 事件/1 Hz | `stamp`, `raw_json`（原样透传或解析后的 JSON 对象） |
| `navigation.map_handover` | `/sky_sentinel/navigation/map_handover` (`std_msgs/String`) | 交接事件 | `stamp`, `raw_json`（交接状态、终止原因、净空、地图版本） |
| `perception.result` | `/sky_sentinel/perception/result` (`PerceptionResult`) | 感知完成 | `stamp`, `inspection_id`, `mission_id`, `device_id`, `device_type`, `detection_status`, `device_state`, `anomaly_type`, `diagnostic_status`, `confidence`, `estimated_reading`, `image_timestamp_sec`, `image_path`, `annotated_image_path`, `quality`, `detections[]`, `diagnostic_message`, `inference_time_ms`, `model_name`, `model_version` |
| `eval.gt_pose` | `/sky_sentinel/gt/model_pose` (`PoseStamped`) | **默认关闭**（开启后 ≤10 Hz 降采样） | `stamp`, `frame_id`, `evaluation_only: true`, `warning: "EVALUATION_ONLY_DO_NOT_USE_FOR_CONTROL"`, `pose` (`Pose3D`) |
| `bridge.health` | Bridge 内部看门狗 | 1 Hz | `stamp`, `motion_status_fresh`, `motion_age_ms`, `ros_connected`, `active_backend_mode`, `active_map_version`, `gt_overlay_enabled` |

> **坐标约定**：`world_pose`、`origin`、`waypoints`、`observation_pose`、`pose` 统一为 `world`（Gazebo ENU，单位：米、四元数 `x,y,z,w`）。

---

## 6. 请求-响应 RPC 接口（Client → Server）

### 6.1 `motion.command`（写控制，受门禁与幂等保护）
- **ROS 2 目标**：`/sky_sentinel/motion/command` (`sky_sentinel_msgs/srv/MotionCommand`)
- **Params**：
  ```json
  {"idempotency_key":"uuid-1","command":"TAKEOFF","target_z_world":1.5,"reason":"operator_takeoff","operator_confirmed":false}
  ```
- **允许的 `command` 枚举**：`TAKEOFF` | `HOVER` | `PAUSE` | `RESUME` | `CANCEL_PATH` | `LAND` | `ABORT` | `ENABLE_EXTERNAL_TRAJ` | `DISABLE_EXTERNAL_TRAJ`。
  - `ABORT` 要求前端完成二次确认（`operator_confirmed: true`）；在 `health_ok == false` 时仍允许下发（`OBSERVE_ONLY` 除外）。
- **Result**：`{"error_code":"OK","accepted":true,"motion_state":"OFFBOARD_PRESTREAM","message":"..."}`

### 6.2 `motion.execute_path`（写控制，受门禁、幂等与地图版本保护）
- **ROS 2 目标**：`/sky_sentinel/motion/execute_path` (`sky_sentinel_msgs/srv/ExecutePath`)
- **Params**：`idempotency_key`, `goal_id`, `path_revision`, `expected_map_version`, `frame_id` (`"world"`), `waypoints[]` (`Pose3D`), `max_speed_mps`, `yaw_rate_radps`, `position_tolerance_m`, `yaw_tolerance_rad`, `settle_time_s`, `timeout_s`。
- **Result**：`{"error_code":"OK","accepted":true,"active_revision":3,"message":"..."}`

### 6.3 `mission.trigger`（写控制，受门禁、幂等与可选地图版本保护）
- **ROS 2 目标**：`/sky_sentinel/mission/trigger` (`sky_sentinel_msgs/srv/TriggerMission`)
- **Params**：`idempotency_key`, `command` (`START` | `PAUSE` | `RESUME` | `CANCEL`), `mission_id`, `mission_config_path`, `expected_map_version`（可选，Zone C 巡检绑定校验）。
- **Result**：`{"error_code":"OK","accepted":true,"current_state":"NAVIGATING","message":"..."}`

### 6.4 `navigation.plan_route`（只读规划校验）
- **ROS 2 目标**：`/sky_sentinel/navigation/plan_route` (`sky_sentinel_msgs/srv/PlanRoute`)
- **Params**：`goal_id`, `start` (`Pose3D`), `goal` (`Pose3D`), `frame_id` (`"world"`), `map_version`。
- **Result**：`{"error_code":"OK","feasible":true,"path_revision":4,"map_version":"v12","min_clearance_m":0.62,"length_m":18.4,"waypoints":[...],"message":"..."}`

### 6.5 `exploration.command`（写控制，受门禁与幂等保护）
- **ROS 2 目标**：`/sky_sentinel/mode_a/command` (`sky_sentinel_msgs/srv/ExplorationCommand`)
- **Params**：`idempotency_key`, `command` (`START` | `CANCEL` | `RELEASE`)。
- **Result**：`{"error_code":"OK","accepted":true,"state":"RUNNING","message":"..."}`

### 6.6 `perception.inspect_device`（按需视觉诊断）
- **ROS 2 目标**：`/sky_sentinel/perception/inspect_device` (`sky_sentinel_msgs/srv/InspectDevice`)
- **Params**：`idempotency_key`, `inspection_id`, `mission_id`, `device_id`, `expected_device_type`, `save_artifacts`, `output_dir`, `camera_pose_world` (`Pose3D`)。
- **Result**：`{"error_code":"OK","success":true,"message":"...","result":{ /* PerceptionResultData */ }}`

### 6.7 `mapping.save_snapshot`（保存地图快照）
- **ROS 2 目标**：`/sky_sentinel/mapping/save_snapshot` (`std_srvs/srv/Trigger`)
- **Params**：`idempotency_key`。
- **Result**：`{"error_code":"OK","success":true,"snapshot_path":"/path/to/map.bt","sha256":"...","message":"..."}`（由服务端解析 `快照路径|SHA-256`）。

### 6.8 `video.set_source`（切换视频桥输入源）
- **目标**：本地 `ros2_gst_video_bridge` 源切换（不涉及任何飞控指令）。
- **Params**：`{"source":"RAW"}` 或 `{"source":"ANNOTATED"}`。
- **Result**：`{"error_code":"OK","accepted":true,"active_source":"ANNOTATED","stream_uri":"udp://127.0.0.1:5600","codec":"H264_RTP","message":"..."}`（若容器无 H.264 编码器，返回实际回退的 `MJPEG_HTTP` URI 与 `codec`）。

### 6.9 `eval.set_gt_overlay`（显式开关评估用 GT 叠加层）
- **目标**：控制 Bridge 是否按需订阅 `/sky_sentinel/gt/model_pose` 并推送 `eval.gt_pose`。
- **Params**：`{"enabled":true}`（默认 `false`）。
- **Result**：`{"error_code":"OK","enabled":true,"evaluation_only":true,"message":"GT overlay enabled for evaluation visualization only"}`
