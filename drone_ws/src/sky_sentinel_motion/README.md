# `sky_sentinel_motion`

## 1. 模块职责

`sky_sentinel_motion` 是 SkySentinel **唯一的运动执行与控制安全责任模块**。它负责：

- 统一承载 `MOCK`、`KINEMATIC`、`OBSERVE_ONLY`、`SITL_CONTROL` 四种运行模式的运动控制后端；
- 维护 13 状态运动状态机（`MotionState`）与 5 阶段中止移交生命周期（`AbortPhase`）；
- 执行 fail-closed 的 10 项控制准入与持续控制权唯一性门禁（`SafetyGuard`）；
- 对传感器、定位、仿真时钟与飞控链路进行实时健康监测（`HealthMonitor`）；
- 管理 PX4 v1.14.3 uORB 适配、二进制与安全参数只读预检、隔离 SITL 会话校验及 FAST-LIO2 视觉里程计桥接。

## 2. 在系统中的位置

```text
Mission (sky_sentinel_mission)
  └── Navigation (sky_sentinel_navigation)
        └── Motion (sky_sentinel_motion)  <-- 唯一运动控制与安全门禁层
              ├── backends/kinematic     (Gazebo 运动学快速回归后端)
              ├── backends/observe_only  (零 /fmu/in/* 发布器只读观察后端)
              └── backends/px4_sitl      (PX4 SITL 动力学受控飞行后端)
```

## 3. 内部目录结构

```text
sky_sentinel_motion/
├── config/                    # motion_default.yaml, px4_safety_policy.json, candidate_trajectory.json, RViz 配置
├── launch/                    # motion.launch.py
└── sky_sentinel_motion/
    ├── core/                  # 平台无关核心域（零 rclpy / px4_msgs / gazebo_msgs 依赖）
    │   ├── models.py          # AdapterMode, PX4Constants, VehicleStateSnapshot, PreflightVerdict, IsolatedSITLRuntime
    │   ├── state_machine.py   # 13 状态 MotionStateMachine 与 5 阶段 AbortPhase
    │   ├── safety_guard.py    # fail-closed SafetyGuard 与 ControlOwnershipLease
    │   ├── health_monitor.py  # 传感器/时钟/定位/PX4 实时健康监控
    │   ├── trajectory_manager.py  # 轨迹包络、坐标原点标定与 SDF 几何校验
    │   ├── path_tracker.py    # 统一版本化路径跟踪器（UnifiedPathTracker）
    │   └── dds_time.py        # 双时钟/DDS 微秒时间戳工具
    ├── backends/              # 统一执行后端契约与三大平台后端实现
    │   ├── base.py            # MotionBackendMode, MotionFeedback, MotionCommandResult, MotionBackendProtocol
    │   ├── kinematic/         # driver_node.py (GazeboKinematicDriver)
    │   ├── observe_only/      # observe_node.py (MotionNode, 零控制发布器)
    │   └── px4_sitl/          # px4_adapter.py, preflight.py, instance.py, executor.py, lio_px4_bridge.py, sitl_motion_node.py
    ├── monitoring/            # telemetry_recorder.py (遥测与误差指标), visualizer.py (RViz2 轨迹/诊断)
    └── ros_interface/         # conversions.py (监控控制话题常量、四元数/yaw 转换)
```

## 4. 核心业务流程与安全红线

1. 默认 `mode=OBSERVE_ONLY`、`enable_real_control=false`、`enable_sitl_control=false`、`auto_write_px4_parameters=false`。
2. 任何 `/fmu/in/*` 控制发布必须通过 `SafetyGuard.authorize_action()`；`OBSERVE_ONLY` 模式下**不创建**任何 `/fmu/in/*` 发布器。
3. Ground Truth 仅用于离线评估与可视化，`SafetyGuard.assert_no_ground_truth_in_control_input()` 显式禁止 GT 进入控制输入。

## 5. 对外 ROS 2 接口

- **Publishes**：`/sky_sentinel/motion/status`（`sky_sentinel_msgs/msg/MotionStatus`）
- **Services**：
  - `/sky_sentinel/motion/execute_path`（`sky_sentinel_msgs/srv/ExecutePath`）
  - `/sky_sentinel/motion/command`（`sky_sentinel_msgs/srv/MotionCommand`）
- **Executables**：`motion_node`（别名 `motion_test_node`）、`sitl_motion_node`、`kinematic_driver_node`、`lio_px4_bridge_node`

## 6. 依赖关系

- 依赖：`sky_sentinel_msgs`、`sky_sentinel_mapping`、Underlay `px4_msgs` / `quadrotor_msgs`、标准 ROS 2 消息。
- 严禁反向依赖 `sky_sentinel_navigation`、`sky_sentinel_mission`、`sky_sentinel_perception` 或 `scripts/`。

## 7. 独立构建、启动与测试

```bash
# 在 skysentinel-dev 容器中构建
colcon build --packages-select sky_sentinel_motion

# 默认 OBSERVE_ONLY 模式启动（零控制发布器）
ros2 launch sky_sentinel_motion motion.launch.py

# 运行单元测试
python3 -m pytest -q tests/m062/test_health_monitor.py \
  tests/m062/test_motion_state_machine.py \
  tests/m062/test_px4_adapter.py \
  tests/m062/test_safety_and_trajectory.py \
  tests/m062/test_observe_only_node.py \
  tests/phase2/test_unified_motion.py
```
