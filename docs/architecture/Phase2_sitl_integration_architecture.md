# SkySentinel Phase 2 — PX4 SITL 全链路自主巡检系统架构

> **历史阶段文档**：本文记录 Phase 2 阶段 PX4 SITL 集成设计；当前总体架构唯一入口见 [`overview.md`](overview.md)。

## 1. 架构演进目标

Phase 2 彻底消除了 M0–M6 中 KINEMATIC 仿真后端与 PX4 SITL 真实控制后端之间的接口割裂：上层 `sky_sentinel_mission`、`sky_sentinel_navigation`、`sky_sentinel_exploration` 不再直接向底层发 `/planning/pos_cmd` 逐点插值或触碰 `/fmu/in/*`，而是通过**同一套类型化 ROS 2 运动接口**与底层运动执行后端交互，实现**唯一运动控制源**与**安全门禁前置**。

```mermaid
flowchart TB
    subgraph Mission["sky_sentinel_mission (任务调度与报告)"]
        IMN["InspectionMissionNode\n多目标优先级调度 / 17态单设备生命周期 / 报告生成"]
    end

    subgraph NavExp["sky_sentinel_navigation & exploration"]
        MN["MissionNavigator\nMode B 3D 分层规划 (Underlay LayeredGlobalPlanner)\n+ Volume 扫掠球体净空 + RouteArbitrator 撤销重规划"]
        EXP["sky_sentinel_exploration\nMode A (Underlay FUEL / traj_server)"]
    end

    subgraph Perc["sky_sentinel_perception (M4 视觉感知)"]
        PN["SkySentinelPerceptionNode\n/sky_sentinel/perception/inspect_device\n(零 Ground Truth 推理依赖)"]
    end

    subgraph UnifiedAPI["sky_sentinel_msgs 统一类型化运动接口"]
        CMD["/sky_sentinel/motion/command (MotionCommand.srv)"]
        EXEC["/sky_sentinel/motion/execute_path (ExecutePath.srv)"]
        STAT["/sky_sentinel/motion/status (MotionStatus.msg, 20Hz)"]
    end

    subgraph Motion["sky_sentinel_motion (唯一运动后端，二选一互斥)"]
        SITL["sitl_motion_node (SITL_CONTROL / OBSERVE_ONLY)\nUnifiedPathTracker + SafetyGuard + HealthMonitor\n+ SITLPX4Adapter + uORB 校验 + 5 阶段 AbortPhase"]
        KIN["kinematic_driver_node (KINEMATIC 快速回归)\nUnifiedPathTracker + /set_entity_state (零 /fmu/in/*)"]
    end

    subgraph Sim["M0.5 物理仿真底座 (Underlay 只读)"]
        PX4["PX4 SITL 1.14.3 + MicroXRCEAgent\n/fmu/in/* & /fmu/out/*"]
        LIO["Mid-360 + IMU + FAST-LIO2 + SimBridge\n/Odometry + /fmu/in/vehicle_visual_odometry"]
        GZ["Gazebo Classic 11 工业管廊\n/drone/camera/image_raw + /sky_sentinel/gt/* (仅评估)"]
    end

    IMN -->|"规划/避障"| MN
    IMN -->|"视觉识别"| PN
    IMN -->|"TAKEOFF/PAUSE/CANCEL/LAND"| CMD
    IMN -->|"版本化 3D 航路"| EXEC
    MN -->|"path_revision 航路"| EXEC
    EXP -->|"EXTERNAL_TRAJ 门控 /planning/pos_cmd"| SITL
    EXP -->|"KINEMATIC /planning/pos_cmd"| KIN

    CMD --> SITL
    EXEC --> SITL
    SITL --> STAT --> IMN

    CMD -.->|"kinematic 模式"| KIN
    EXEC -.->|"kinematic 模式"| KIN
    KIN -.-> STAT

    SITL -->|"SafetyGuard 授权后 /fmu/in/*"| PX4
    PX4 --> LIO
    LIO -->|"/Odometry (world<-camera_init 一次性锚点)"| SITL
    GZ --> LIO
    GZ -->|"/drone/camera/image_raw"| PN
```

---

## 2. 统一运动后端接口契约（`sky_sentinel_msgs`）

| 接口名称 | 类型 | 方向 | 核心字段与契约说明 |
|---|---|---|---|
| `/sky_sentinel/motion/status` | `sky_sentinel_msgs/msg/MotionStatus` | Motion → Mission / Nav | 20 Hz 统一状态：`backend_mode`、`motion_state`、`abort_phase`、`armed`、`offboard_active`、`landed`、`failsafe`、`ekf_ev_active`、`health_ok`、`world_pose`（来自 FAST-LIO2 或 KINEMATIC，严禁 GT）、`active_path_revision`、`goal_status`、`distance_to_goal_m`、`yaw_error_rad` |
| `/sky_sentinel/motion/command` | `sky_sentinel_msgs/srv/MotionCommand` | Mission → Motion | 支持 `TAKEOFF` / `HOVER` / `PAUSE` / `RESUME` / `CANCEL_PATH` / `ENABLE_EXTERNAL_TRAJ` / `DISABLE_EXTERNAL_TRAJ` / `LAND` / `ABORT`；`OBSERVE_ONLY` 下全部 fail-closed 拒绝 |
| `/sky_sentinel/motion/execute_path` | `sky_sentinel_msgs/srv/ExecutePath` | Mission / Nav → Motion | 提交带 `goal_id`、`path_revision`、`frame_id`（`world` 或 `camera_init`）、`waypoints[]`、速度/容限/稳定时间/超时的路径；`UnifiedPathTracker` 严格拒绝 `path_revision <= active_revision` 过期路径并无跳变撤销旧路径 |

---

## 3. 修改与新增 ROS 2 Package 清单

- **`sky_sentinel_msgs`（扩展）**：新增 `MotionStatus.msg`、`MotionCommand.srv`、`ExecutePath.srv`。
- **`sky_sentinel_motion`（扩展）**：
  - 新增 `path_tracker.py`（`UnifiedPathTracker`、`TunnelEnvelope`、`PathRequest`，KINEMATIC 与 SITL 共用）；
  - 新增 `unified_sitl_motion_node.py`（注册入口 `sitl_motion_node`，内置 `SITLRuntimeHandle` 安全核验、`STEADY_TIME` 墙钟主循环、每周期 `SafetyGuard.evaluate`、uORB `landed`/`cs_ev_pos`/`vehicle_command_ack` 闭环、5 阶段 `AbortPhase` 与缓降 `Z=0.25m` 交接 PX4 自动降落上锁）；
  - 升级 `kinematic_driver_node.py` 暴露完全一致的 `/sky_sentinel/motion/*` 接口，100% 保持历史 `/planning/pos_cmd` 兼容。
- **`sky_sentinel_navigation`（扩展）**：新增 `mission_navigator.py`（`MissionNavigator`，复用 Underlay `LayeredGlobalPlanner` + `Volume` 扫掠球体净空 + `RouteArbitrator` 动态障碍旧路径撤销与版本递增重规划）。
- **`sky_sentinel_mission`（扩展）**：
  - 升级 `inspection_mission_node.py` 通过统一 `/sky_sentinel/motion/*` 接口执行自动起飞、多设备航路导航、对准、拍照、返航与缓降上锁；
  - 修复 `inspection_executor.py` 全部设备失败且返航失败时误报 `COMPLETED` 的终态缺陷；
  - 升级 `launch/skysentinel_full_system.launch.py` 与 `launch/inspection_mission.launch.py` 支持 `motion_backend:=kinematic | observe_only | sitl_control` 互斥启动；
  - 新增真实 SDF 净空验证后的 SITL 巡检配置 `config/sitl_inspection_mission.yaml`。
- **其余 6 包（`sky_sentinel_world`、`sky_sentinel_description`、`sky_sentinel_gt_plugin`、`sky_sentinel_mapping`、`sky_sentinel_exploration`、`sky_sentinel_perception`）**：零破坏复用，全部通过历史回归。

---

## 4. 统一启动与运行方式

```bash
# 1. 在 skysentinel-dev 容器内干净构建
cd /workspace/SkySentinel
./scripts/build.sh
source ./scripts/env.sh

# 2a. 运行真实 PX4 SITL 全链路 5 目标自主工业巡检演示（自动拉起 M0.5 + unified Launch）
python3 /workspace/SkySentinel/scripts/phase2/run_sitl_inspection.py \
  --output-dir /workspace/SkySentinel/logs/phase2_sitl_demo --domain-id 42

# 2b. 运行真实 PX4 SITL 单目标与移动中故障保护验证（single_target | moving_cancel | moving_ev_loss | duplicate_source）
python3 /workspace/SkySentinel/scripts/phase2/verify_sitl_motion.py \
  --scenario single_target --domain-id 42

# 2c. 在 KINEMATIC 后端下运行快速回归（同一套上层 Launch 与 Mission 代码）
ros2 launch sky_sentinel_mission skysentinel_full_system.launch.py motion_backend:=kinematic
```
