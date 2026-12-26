# SkySentinel Formal ROS 2 Interfaces

This document summarizes the active typed ROS 2 contracts connecting **Mission**, **Navigation**, **Motion**, and **Perception**.

## 1. Custom Messages & Services (`sky_sentinel_msgs`)

| Interface | Kind | Purpose |
|---|---|---|
| `sky_sentinel_msgs/msg/MotionStatus` | Msg | Unified motion backend telemetry (`backend_mode`, `motion_state`, `abort_phase`, `armed`, `offboard_active`, `landed`, `failsafe`, `ekf_ev_active`, `health_ok`, `world_pose`, `active_path_revision`, `goal_status`, `distance_to_goal_m`). |
| `sky_sentinel_msgs/srv/MotionCommand` | Srv | Lifecycle and safety commands (`TAKEOFF`, `HOLD`, `PAUSE`, `RESUME`, `CANCEL_PATH`, `LAND`, `ABORT`, `ENABLE_EXTERNAL_TRAJ`, `DISABLE_EXTERNAL_TRAJ`). |
| `sky_sentinel_msgs/srv/ExecutePath` | Srv | Versioned world-frame trajectory execution (`goal_id`, `path_revision`, `waypoints`, `max_speed_mps`, tolerances, timeout). |
| `sky_sentinel_msgs/srv/PlanRoute` | Srv | Certifies world-frame start/goal against the loaded map, returning feasibility, the map and path versions, route and clearance. |
| `sky_sentinel_msgs/msg/NavigationMapSlice` | Msg | Active map version and a standard world-frame occupancy grid at a single altitude. |
| `sky_sentinel_msgs/srv/ExplorationCommand` | Srv | Requests Mode A START or CANCEL. Navigation uses RELEASE internally to request Motion hold during successful handover. The exploration status stream reports the terminal reason. |
| `sky_sentinel_msgs/srv/TriggerMission` | Srv | Mission control (`START`, `PAUSE`, `RESUME`, `CANCEL`) returning `accepted`, `message`, and `current_state`. |
| `sky_sentinel_msgs/msg/MissionSummary` | Msg | Structured multi-device mission summary and per-device outcomes. |
| `sky_sentinel_msgs/srv/InspectDevice` | Srv | Synchronous device visual inspection request returning `PerceptionResult`. |
| `sky_sentinel_msgs/msg/PerceptionResult` | Msg | Typed quality gate, device detection, state recognition, anomaly classification, confidence, and image evidence paths. |

## 2. Active Runtime Endpoints

| Endpoint | Type | Owner / Direction |
|---|---|---|
| `/sky_sentinel/navigation/plan_route` | `PlanRoute` | `sky_sentinel_route_planner` (server) |
| `/sky_sentinel/navigation/map_slice` | `NavigationMapSlice` | `sky_sentinel_route_planner` (pub) |
| `/sky_sentinel/mode_a/command` | `ExplorationCommand` | Mode A supervisor (server) |
| `/sky_sentinel/mission/trigger` | `TriggerMission` | `sky_sentinel_inspection_mission_node` (server) |
| `/sky_sentinel/mission/summary` | `MissionSummary` | `sky_sentinel_inspection_mission_node` (pub) |
| `/sky_sentinel/motion/command` | `MotionCommand` | `sky_sentinel_kinematic_driver` or `sky_sentinel_sitl_motion_node` (server) |
| `/sky_sentinel/motion/execute_path` | `ExecutePath` | `sky_sentinel_kinematic_driver` or `sky_sentinel_sitl_motion_node` (server) |
| `/sky_sentinel/motion/status` | `MotionStatus` | Active Motion backend (pub, ~20–22 Hz) |
| `/sky_sentinel/perception/inspect_device` | `InspectDevice` | `sky_sentinel_perception_node` (server) |
| `/sky_sentinel/gt/{model_pose,imu_pose,lidar_pose}` | `PoseStamped` / `Odometry` | `sky_sentinel_gt_plugin` (**evaluation & visualization only; never control/perception input**) |

## 3. Coordinate Frames

- **`world`**: Gazebo ENU world frame (mission targets, `ExecutePath` waypoints, `MotionStatus.world_pose`).
- **`camera_init`**: FAST-LIO2 / OctoMap local odometry frame, anchored once to `world` at startup (`world_anchor_node`).
- **`body` / `base_link`**: UAV FLU body frame; PX4 adapter converts ENU/FLU ↔ NED/FRD via `sky_sentinel_mapping.transforms`.

### 探索地图采集

Mapping 的 `enable_live_octomap:=true` 启动选项从 `/livox/lidar/pointcloud` 保留带源时间和坐标的有效 Mid-360 射线，发布到 `/sky_sentinel/mapping/sensor_rays`。OctoMap 在 `camera_init` 构建三态地图。`/sky_sentinel/mapping/save_snapshot`（`std_srvs/srv/Trigger`）返回 `快照路径|SHA-256`。运动学运行已有固定 TF 时应设置 `enable_world_anchor:=false`。

GCS-2 探索实例通过 `/sky_sentinel/navigation/map_handover`（`std_msgs/msg/String`）反馈交接状态（含 `RELEASING`、`WAITING_FOR_HOVER`、`CAPTURING`、`SETTLING_ALTITUDE`、`READY`、`FAILED`）、探索终止原因、净空和地图版本。当悬停高度高于认证体素切片最高层时，Navigation 发布 `SETTLING_ALTITUDE`，由 `native_explorer_node` 调用 `/sky_sentinel/motion/execute_path` 自动降回认证高度层（20s 超时兜底）后再切至 `READY`。控制请求及 Motion 反馈继续使用正式的类型化服务和消息。

## 4. GCS-3 Payload, Archive and Flight-Log HTTP API

这些是本地 loopback Gateway 接口，不是 ROS 控制接口。拍照/录像只读取真实相机帧，不发布 `/fmu/in/*`，也不绕过 Motion。

| HTTP endpoint | Method | 语义 |
|---|---|---|
| `/api/payload/capture` | POST | 保存当前新鲜 RGB 帧；`inspect:true` 时调用已有 `InspectDevice` 服务 |
| `/api/payload/record/start` | POST | 以真实连续相机帧启动本地 MP4 记录 |
| `/api/payload/record/stop` | POST | 停止记录并保存带 SHA-256 的媒体资产 |
| `/api/archive/missions` | GET | 查询 SQLite 任务档案 |
| `/api/archive/mission/<id>` | GET | 查询任务、巡检、媒体、检测、复核和事件 |
| `/api/archive/media/<asset_id>` | GET | 读取已校验的媒体文件 |
| `/api/archive/review` | POST | 写入人工复核记录 |
| `/api/archive/report` | POST | 生成 HTML 和 JSON 报告 |
| `/api/flight-logs` | GET | 基于 `stat` + 魔数头的快速 ULog 列表（默认扫描 `logs/runtime/*/px4_stack/px4/log/*/*.ulg`） |
| `/api/flight-logs/<rel>` | GET | 懒加载解析单个 ULog 的元数据、字段列表、时长与 SHA-256 |
| `/api/flight-logs/<rel>/series` | GET | 按 `field` 与 `limit` 读取时序曲线采样（LRU 缓存上限 2 份 `ULog`） |
| `/api/control/mission` | POST | 提交 Zone C 巡检任务（支持自定义 `PT1–PT5` 等航点生成 Mission manifest 并经 `Navigation → Motion` 执行） |

档案记录同时保留 ROS 仿真时间、UTC 和单调接收时间；媒体按内容哈希寻址，重复请求不会产生重复文件。
