# 10 个 ROS 2 Package 架构与依赖矩阵

## 1. Package 职责、内部目录与依赖

| Package | 构建类型 | 内部目录分层 | 核心职责 | 允许依赖 |
|---|---|---|---|---|
| [`sky_sentinel_msgs`](../../drone_ws/src/sky_sentinel_msgs/README.md) | `ament_cmake` | `msg/` (7), `srv/` (4) | 跨模块类型化消息与服务契约 | 仅标准 ROS 2 消息 |
| [`sky_sentinel_description`](../../drone_ws/src/sky_sentinel_description/README.md) | `ament_cmake` | `urdf/`, `config/`, `launch/` | 无人机 URDF/Xacro 与外参权威定义 | 无业务包依赖 |
| [`sky_sentinel_world`](../../drone_ws/src/sky_sentinel_world/README.md) | `ament_cmake` | `worlds/`, `models/` (6类), `config/`, `scripts/`, `test/` | 工业管廊场景、6 类双态设备模型与资产测试 | 无业务包依赖 |
| [`sky_sentinel_gt_plugin`](../../drone_ws/src/sky_sentinel_gt_plugin/README.md) | `ament_cmake` | `src/` | 50 Hz 仿真时间 Ground Truth C++ 插件 | 仅 Gazebo / `rclcpp` |
| [`sky_sentinel_mapping`](../../drone_ws/src/sky_sentinel_mapping/README.md) | `ament_cmake` + Python | `core/`, `ros_interface/`, `src/read_tree.cpp` | `WorldAnchor`、坐标变换、三态体素、EDT 净空、版本化快照 | 标准 ROS 2 / `octomap` |
| [`sky_sentinel_exploration`](../../drone_ws/src/sky_sentinel_exploration/README.md) | `ament_python` | `core/`, `ros_interface/` | Mode A（FUEL）监督、管廊分区覆盖率、控制隔离与终止策略 | Underlay Mode A + `mapping` |
| [`sky_sentinel_navigation`](../../drone_ws/src/sky_sentinel_navigation/README.md) | `ament_python` | `core/`, `adapters/`, `application/`, `ros_interface/` | Mode B 全局规划/APF 适配、净空校验、路径仲裁、有界恢复与重规划 | Underlay Mode B + `mapping` |
| [`sky_sentinel_motion`](../../drone_ws/src/sky_sentinel_motion/README.md) | `ament_python` | `core/` (含 `ports.py`), `backends/{kinematic,observe_only,px4_sitl}/`, `monitoring/`, `ros_interface/` | 唯一运动执行层：13 态状态机、`AbortPhase`、`SafetyGuard`、`HealthMonitor`、三大后端 | `msgs`, `mapping`, Underlay `px4_msgs` |
| [`sky_sentinel_perception`](../../drone_ws/src/sky_sentinel_perception/README.md) | `ament_python` | `core/`, `application/`, `ros_interface/` | 图像质量门禁、工业设备检测、状态识别、异常诊断与结果归档 | `msgs`, `sensor_msgs`, `cv_bridge` (**零 GT**) |
| [`sky_sentinel_mission`](../../drone_ws/src/sky_sentinel_mission/README.md) | `ament_python` | `core/`, `application/`, `ros_interface/` | 任务生命周期、多目标调度、单设备巡检执行、观察对准、报告与统一 Launch | `msgs`, `navigation`, `perception`, `motion`, `description` |

## 2. 分层依赖原则（自动门禁校验）

```text
ros_interface / backends / adapters  ──▶  application  ──▶  core (models, ports, state_machine, rules)
```

- **Core 层纯净化**：6 个 Python 业务包的 `core/` 目录严禁导入 `rclpy`、`px4_msgs`、`gazebo_msgs`。
- **依赖倒置（DIP）**：
  - `sky_sentinel_motion/core/ports.py` 定义 `MotionBackendProtocol`、`MotionFeedback`、`MotionCommandResult`；三大后端实现该契约。
  - `sky_sentinel_motion/core/models.py` 定义抽象基类 `IsolatedSITLRuntime` 与 `PreflightVerdict`，`SafetyGuard` 不反向依赖 `backends/px4_sitl`。
- **零 `scripts/` 反向依赖**：正式包严禁 `sys.path.insert` 或 `import scripts`。

## 3. 配置加载与权威参数源

| 配置类别 | 权威文件 | 实际加载入口 | 一致性校验 |
|---|---|---|---|
| 传感器外参 | `sky_sentinel_description/config/sensor_extrinsics.yaml` | `iris_mid360.urdf.xacro`、`test_model_assets.py` | `lidar_to_imu_z=0.14m`、`lidar_to_base_z=0.16m` 全仓一致 |
| PX4 安全策略 | `sky_sentinel_motion/config/px4_safety_policy.json` | `preflight.py`、`observe_node.py`、`sitl_motion_node.py`、`instance.py` | `enable_real_control=false` 强制门禁 |
| Motion 默认参数 | `sky_sentinel_motion/config/motion_default.yaml` | `sky_sentinel_motion/launch/motion.launch.py` | `enable_real_control=false` |
| Exploration 参数 | `sky_sentinel_exploration/config/mode_a_tunnel.yaml` | `mode_a_exploration.launch.py` | 外参偏移与权威源一致 |
| Mapping / Nav / Perception | 各包 `config/*_default.yaml` | 各包 `launch/*.launch.py` | CI YAML 语法校验 |
| Mission / SITL 任务 | `inspection_mission_default.yaml`、`sitl_inspection_mission.yaml` | `skysentinel_full_system.launch.py`、`run_sitl_inspection.py` | `enable_real_control=false` |

## 4. 机器人描述与工业模型资产规范

- **无人机本体**：以 `sky_sentinel_description/urdf/iris_mid360.urdf.xacro` 为单一真源，不在多个包重复硬编码外参。
- **工业设备模型库**：6 类独立 SDF 模型目录位于 `sky_sentinel_world/models/`（压力表、阀门、电控柜各正常/异常双态），通过 `env-hooks` 暴露 `GAZEBO_MODEL_PATH`，World 仅负责场景组合；程序化批量布局脚本保留在 `sky_sentinel_world/scripts/`。
