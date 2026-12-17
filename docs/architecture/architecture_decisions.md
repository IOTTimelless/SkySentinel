# 关键架构决策记录（ADR）

## ADR-01：保持 Underlay 只读并复用成熟 Mode A / Mode B 算法

- **决策**：`/workspace/mid360-uav-sim` 保持只读 Underlay；SkySentinel Overlay 仅负责适配、监督、地图治理、安全门禁与业务编排，不重写 FUEL、LKH TSP、Kinodynamic A*、B-spline、FAST-LIO2、OctoMap、`layered_global_planner` 或 APF。
- **理由**：降低算法回归风险，聚焦工业巡检系统工程化与安全闭环；通过 `SKY_SENTINEL_UNDERLAY_ROOT` 显式引用并 fail-closed。

## ADR-02：6 个业务包统一采用 `core / application / adapters|backends / ros_interface` 分层

- **决策**：将纯业务逻辑、数据模型、状态机、安全规则放入 `core/`，并由 CI 强制检查 `core/` 零 `rclpy`、`px4_msgs`、`gazebo_msgs` 依赖。
- **理由**：核心逻辑可在纯 Python 环境中快速离线单元测试，与 ROS 2 生命周期及具体仿真/飞控平台彻底解耦。

## ADR-03：依赖倒置 — `MotionBackendProtocol` 归属 `core/ports.py`，`IsolatedSITLRuntime` 归属 `core/models.py`

- **决策**：将统一后端接口（`MotionBackendMode`、`MotionFeedback`、`MotionCommandResult`、`MotionBackendProtocol`）放在 `sky_sentinel_motion/core/ports.py`（`backends/base.py` 保留兼容重导出）；将 `IsolatedSITLRuntime` 抽象基类放在 `core/models.py`。
- **理由**：消除 `core -> backends` 的反向依赖，同时保持 `SafetyGuard` 对 SITL 隔离实例的严格 `isinstance` 类型校验不降级，并让 `KINEMATIC`、`OBSERVE_ONLY`、`SITL_CONTROL` 三个后端统一通过 `get_feedback()` → `feedback_to_motion_status_msg()` 发布 `/sky_sentinel/motion/status`。

## ADR-04：Motion 为唯一运动控制源 + Fail-Closed 安全门禁

- **决策**：Mission 不发布 `/planning/pos_cmd` 或 `/fmu/in/*`；Navigation 不直接向飞控发控；全仓库所有配置默认 `enable_real_control: false`，`OBSERVE_ONLY` 零 `/fmu/in/*` 发布器，`SITL_CONTROL` 必须经过容器隔离、二进制哈希、参数只读预检与单 DDS 会话校验。
- **理由**：防止多控制源竞争和未授权真实发控，确保 `ABORT != 已安全降落`（由 5 阶段 `AbortPhase` 显式追踪至 PX4 确认着陆上锁）。

## ADR-05：Ground Truth 严格隔离于控制与感知推理之外

- **决策**：`sky_sentinel_gt_plugin` 与 `anomaly_ground_truth.yaml` 仅服务于离线误差统计、评分和 RViz2 可视化；`SafetyGuard` 与 `check_engineering_consistency.py` 双向门禁禁止 GT 进入控制输入或 `sky_sentinel_perception`。
- **理由**：避免仿真真值掩盖定位漂移或伪造视觉识别能力，确保算法评估真实可信。

## ADR-06：URDF/Xacro 描述与 6 类工业 SDF 模型库分离管理

- **决策**：无人机本体与外参统一由 `sky_sentinel_description`（`iris_mid360.urdf.xacro` + `sensor_extrinsics.yaml`）定义；工业设备拆分为 `sky_sentinel_world/models/` 下 6 个独立 SDF 模型目录，World 负责组合，不强行将静态工业设备转为 URDF。
- **理由**：兼顾 Gazebo 复用性、RViz2 机器人 TF 准确性与低维护成本。
