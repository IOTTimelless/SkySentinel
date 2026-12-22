# SkySentinel 系统架构（GCS-4 基线）

## 当前结论

SkySentinel 当前是 ROS 2 Overlay 工程，包含 10 个正式 ROS 2 Package。`scripts/bringup.sh` 仅启动业务组合 Launch，不能单独启动 Gazebo、传感器、地图、Gateway 或完整 Zone profile。GCS-4 的统一系统入口是 `scripts/skysentinel.sh`，它复用经过 GCS-3 验证的 `scripts/gcs2_kinematic_start.py`，并增加 profile、实例清单、preflight、readiness、status 和精确停止。

## 运行边界

当前可交付验收范围为 `KINEMATIC` 仿真。`OBSERVE_ONLY` 可用于只读监控，`SITL_CONTROL` 仍受安全门禁和独立验收约束。PX4、ARM、Offboard、真实飞行不属于本入口的默认能力。Underlay `/workspace/mid360-uav-sim` 只读复用。

```mermaid
flowchart LR
  U[Operator] --> L[scripts/skysentinel.sh]
  L --> R[skysentinel_runtime.py]
  R --> P[Runtime profile]
  R --> S[gcs2_kinematic_start.py]
  S --> G[Gazebo Classic]
  S --> T[TF publishers]
  S --> M[Motion KINEMATIC]
  S --> N[Navigation]
  S --> X[Perception]
  S --> I[Inspection Mission]
  S --> W[Gateway REST/SSE]
  W --> F[Ground Station frontend]
  M --> N
  I --> N
  N --> M
```

## Package职责与接口

- `sky_sentinel_description` 提供 URDF/Xacro、传感器外参与机器人 TF。
- `sky_sentinel_world` 提供工业 World、设备 SDF、材质和 Gazebo 资源。
- `sky_sentinel_msgs` 提供 Motion、Mission、Navigation、Perception 的类型化 Msg/Srv。
- `sky_sentinel_mapping` 提供地图、坐标转换、快照和净空数据。
- `sky_sentinel_exploration` 监督 Underlay Mode A、Frontier 和探索终止。
- `sky_sentinel_navigation` 复用 Underlay Mode B，负责路径规划、净空校验、版本仲裁和重规划。
- `sky_sentinel_motion` 是唯一运动执行和安全守卫，提供 `KINEMATIC`、`OBSERVE_ONLY` 和门控的 `SITL_CONTROL`。
- `sky_sentinel_perception` 只接收相机和设备语义配置，Ground Truth 只用于独立评价。
- `sky_sentinel_mission` 编排多目标巡检，通过 Navigation 和 Motion 服务执行路径。

正式 Gateway 订阅 Motion、Odometry、clock、点云、RGB、Mission/Perception 状态和地图接口，并通过受限的业务 Service 客户端访问任务、规划、Motion 和 Perception。Gateway 不发布 `/fmu/in/*`，不调用 Gazebo 状态修改服务作为控制路径。

## 场景与配置

`config/runtime/zone_a_exploration.json` 绑定 Zone A Mode A 探索。`config/runtime/zone_c_inspection.json` 绑定 Zone C 的 `tunnel.bt` 和 `gcs2_zone_c_mission.yaml`。Zone A 地图和 Zone C 巡检地图不可互换。每个实例使用独立 ROS Domain、Gazebo loopback URI、Gateway 端口、日志目录和 `instance.json`。

## 生命周期与健康

生命周期状态由 `skysentinel_runtime.py` 管理。`preflight` 验证 profile、Underlay、loopback 端口和本入口的残留实例。`start` 记录父进程 PID 和运行参数，等待 Gateway health 的七个必需源（clock、motion、odom、camera、camera_info、pointcloud、tf）以及当前 profile 声明的业务服务就绪后才标记 `READY`。Mission profile 要求 Motion、Navigation、Mission、Perception 服务。Exploration profile 要求 Motion、Navigation、Mode A 服务。完整服务清单仍在诊断中展示。`status` 将进程和 Gateway 反馈区分为 `READY`、`DEGRADED`、`STOPPED`。`stop` 仅向本实例的进程组发送信号。

完整长期运行、三轮启动停止、60 分钟稳定性和 Zone A/Zone C 三套演示属于 GCS-4 运行验收，不能由静态架构或单次 Gateway 连通代替。
