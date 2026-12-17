# Motion 运动控制完整生命周期

> 源码目录：`drone_ws/src/sky_sentinel_motion/sky_sentinel_motion/`

## 1. 图三：运动控制完整生命周期图（含正常链路与异常/AbortPhase 分支）

```mermaid
stateDiagram-v2
  [*] --> IDLE

  state "正常受控执行链" as NORMAL {
    IDLE --> PRECHECK : 收到控制任务 / 启飞请求
    PRECHECK --> WAIT_AUTHORIZATION : Preflight + Health + Trajectory + 原点标定通过
    WAIT_AUTHORIZATION --> OFFBOARD_PRESTREAM : SafetyGuard 10项准入全部通过 (ControlOwnershipLease=active)
    OFFBOARD_PRESTREAM --> ARM : 持续发布 OffboardControlMode + Setpoint >= 1.5s
    ARM --> TAKEOFF : PX4 VehicleStatus.arming_state==ARMED 且 nav_state==OFFBOARD
    TAKEOFF --> HOVER : 到达目标高度且速度稳定 (Feedback Driven)
    HOVER --> TRANSLATE : 接收版本化 ExecutePath (UnifiedPathTracker 校验包络与版本号)
    TRANSLATE --> RETURN : 巡检任务全部完成 / 收到 RETURN 指令
    RETURN --> LAND : 返航到原点上方且稳定
    LAND --> DISARM : PX4 VehicleLandDetected.landed==True (或低空移交 AUTO_LAND)
    DISARM --> COMPLETE : PX4 arming_state==STANDBY
  }

  state "异常检测与 5 阶段 AbortPhase 移交" as ABORT_FLOW {
    MISSION_ABORTED --> HANDOVER_REQUESTED : 停止推进原路径 + 撤销 active_goal
    HANDOVER_REQUESTED --> AWAITING_PX4_CONFIRMATION : 发送 NAV_LAND / 停止 Offboard 触发 COM_OBL_RC_ACT=4
    AWAITING_PX4_CONFIRMATION --> SAFE_EXIT_COMPLETE : 确认 PX4 landed==True 且 arming_state==STANDBY
  }

  PRECHECK --> ABORT_FLOW : 预检失败 / 未授权 / 超时
  WAIT_AUTHORIZATION --> ABORT_FLOW : 拒绝授权 / 超时
  OFFBOARD_PRESTREAM --> ABORT_FLOW : 健康异常 / 控制源冲突 / 人工取消
  ARM --> ABORT_FLOW : ARM 拒绝 / 超时
  TAKEOFF --> ABORT_FLOW : 定位断流 / EV 失效 / 越界 / 姿态超限 / 人工取消
  HOVER --> ABORT_FLOW : 通信中断 / 时间异常 / 控制源冲突 / 人工取消
  TRANSLATE --> ABORT_FLOW : Offboard 丢失 / 定位失效 / 跟踪误差超限 / 人工取消
  RETURN --> ABORT_FLOW : 通信中断 / 定位失效 / 人工取消
  LAND --> ABORT_FLOW : 降落超时 / PX4 failsafe

  COMPLETE --> [*]
  SAFE_EXIT_COMPLETE --> [*]
```

## 2. 关键控制链路 10 问（源码实证）

| # | 问题 | 源码实证答案（文件与类/函数） |
|---|---|---|
| 1 | **运动指令从哪里进入？** | 上层 `Mission` 通过类型化 ROS 2 Service `/sky_sentinel/motion/command`（`MotionCommand.srv`）与 `/sky_sentinel/motion/execute_path`（`ExecutePath.srv`）进入 `UnifiedSITLMotionNode`（`backends/px4_sitl/sitl_motion_node.py`）或 `GazeboKinematicDriver`（`backends/kinematic/driver_node.py`）。 |
| 2 | **谁负责检查指令合法性？** | `UnifiedPathTracker.submit_path()`（`core/path_tracker.py`）校验非空航点、管廊安全包络（`TunnelEnvelope`）及单调递增 `path_revision`（拒绝过期版本）；`TrajectoryManager`（`core/trajectory_manager.py`）校验轨迹边界与 SDF 几何净空。 |
| 3 | **谁决定当前状态是否允许执行？** | `SafetyGuard.evaluate()` 与 `authorize_action()`（`core/safety_guard.py`）执行 10 项 fail-closed 准入检查并签发 `ControlOwnershipLease`；`MotionStateMachine.tick()`（`core/state_machine.py`）按 13 状态转移规则推进。 |
| 4 | **谁转换为 PX4 控制指令？** | `PX4ControlAdapter` / `SITLPX4Adapter`（`backends/px4_sitl/px4_adapter.py`）调用 `sky_sentinel_mapping.core.transforms` 完成 ENU→NED 位置与偏航转换、FLU→FRD 速度转换，编码为 `OffboardControlMode`、`TrajectorySetpoint`、`VehicleCommand`。 |
| 5 | **谁维护 Offboard 心跳？** | `UnifiedSITLMotionNode._on_control_tick()`（默认 22 Hz）持续调用 `adapter.publish_offboard_control_mode()` 与 `adapter.publish_trajectory_setpoint()`，每次发布都经由 `SafetyGuard.authorize_action()` 门禁。 |
| 6 | **谁监控 PX4 真实反馈？** | `SITLPX4Adapter` 订阅 `/fmu/out/vehicle_status`、`vehicle_local_position`、`vehicle_command_ack`、`vehicle_land_detected`、`timesync_status`；`UnifiedSITLMotionNode._poll_uorb_and_safety()` 定期核对 uORB `ekf2` EV 融合状态，并通过 `get_feedback()` → `feedback_to_motion_status_msg()` 发布 `/sky_sentinel/motion/status`。 |
| 7 | **谁检测控制源冲突？** | `MotionNode._poll_tf_and_control_graph()` 与 `UnifiedSITLMotionNode` 持续扫描 `CONTROL_TOPICS_MONITORED`（`/fmu/in/{offboard_control_mode,trajectory_setpoint,vehicle_command}`）的外部发布者并上报 `HealthMonitor.update_control_publishers()`；`SITLRuntimeHandle`（`backends/px4_sitl/instance.py`）+ `verify_single_dds_participant()` 校验单 DDS 会话。 |
| 8 | **谁发现定位、通信与时间异常？** | `HealthMonitor.evaluate()`（`core/health_monitor.py`）实时检测 `/clock` 倒退/停滞、LiDAR/IMU/FAST-LIO2 断流、PX4 状态/本地位置超时、TF 断链及多控制源冲突；`UnifiedSITLMotionNode` 额外检查姿态倾角（`max_tilt_rad`）与跟踪误差（`max_tracking_err_m`）。 |
| 9 | **异常后如何进入 `AbortPhase`？** | 任一致命故障或人工 `ABORT` 触发 `_enter_abort()` / `MotionStateMachine.trigger_abort()`，立即终止原路径推进，将 `AbortPhase` 置为 `MISSION_ABORTED → HANDOVER_REQUESTED`，向 PX4 发送 `NAV_LAND` 或移交飞控 failsafe（`COM_OBL_RC_ACT=4`）。 |
| 10 | **如何完成安全接管、降落和上锁？** | `_step_abort()` / `MotionStateMachine` 停留在 `AWAITING_PX4_CONFIRMATION`，持续等待真实 PX4 反馈 `landed==True` 且 `arming_state==STANDBY`，确认后才进入终态 `SAFE_EXIT_COMPLETE`（明确区分“中止指令已发出”与“飞行器已安全着陆上锁”）。 |

## 3. 三大后端对比

| 后端 | 节点 | `backend_mode` | `/sky_sentinel/motion/status` | `/fmu/in/*` 发布器 | 用途与定位 |
|---|---|---|---|---|---|
| `KINEMATIC` | `kinematic_driver_node` | `KINEMATIC` | 发布（20 Hz） | 无（写 `/set_entity_state`） | 快速回归、逻辑闭环与上层联调 |
| `OBSERVE_ONLY` | `motion_node` | `OBSERVE_ONLY` | 发布（只读） | **严格为 0** | 静止仿真健康观测、预检与安全门禁验证 |
| `SITL_CONTROL` | `sitl_motion_node` | `SITL_CONTROL` | 发布（22 Hz） | 仅隔离 SITL 授权后创建 | 隔离 Docker PX4 SITL 动力学受控飞行 |
