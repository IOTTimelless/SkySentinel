# SkySentinel M6 — 完整自主工业巡检系统架构

> **历史阶段文档**：本文记录 M6 阶段系统集成架构（后续已在 Phase 2 与工程治理中演进）；当前总体架构唯一入口见 [`overview.md`](overview.md)。

## 1. 最终 10 包 ROS 2 Overlay 软件架构

SkySentinel 已从早期实验脚本拼装形态，完整演进为 **10 个职责清晰、零反向依赖、可独立干净构建的正式 ROS 2 Package**（Underlay `/workspace/mid360-uav-sim` 保持只读复用）：

```mermaid
flowchart TB
  subgraph ASSETS["模型与场景层"]
    DESC["sky_sentinel_description<br/>URDF/Xacro + 外参真相源 + robot_state_publisher"]
    WORLD["sky_sentinel_world<br/>工业管廊 World + 6 独立设备模型库 + 材质库"]
    GT["sky_sentinel_gt_plugin<br/>50 Hz 仿真时间真值插件 (仅用于离线评价)"]
  end

  subgraph INTERFACES["类型化接口层"]
    MSGS["sky_sentinel_msgs<br/>PerceptionResult / InspectDevice / MissionSummary / TriggerMission"]
  end

  subgraph CORE["核心业务层"]
    MAP["sky_sentinel_mapping<br/>WorldAnchor / MapSnapshot / 三态 Volume / EDT"]
    EXP["sky_sentinel_exploration<br/>FUEL Mode A 适配与探索监督"]
    NAV["sky_sentinel_navigation<br/>3D 分层规划 / APF / 有界恢复 / 动态障碍监测"]
    MOT["sky_sentinel_motion<br/>PX4 SITL 适配器 / SafetyGuard / 13态FSM / 运动学后端"]
    PERC["sky_sentinel_perception<br/>CameraAdapter / 质量门禁 / 三类设备检测 / 异常诊断"]
    MIS["sky_sentinel_mission<br/>探索-导航闭环 + 多目标巡检调度 / 17态执行 / 报告生成"]
  end

  MSGS --> PERC & MIS
  WORLD --> EXP & NAV & PERC
  DESC --> MIS
  MAP --> NAV & MIS
  EXP --> MIS
  NAV --> MIS
  MOT --> MIS
  PERC --> MIS
```

## 2. 统一系统启动与关闭入口

- **ROS 2 统一组合 Launch**：`ros2 launch sky_sentinel_mission skysentinel_full_system.launch.py`
  - 启动 `sky_sentinel_description/robot_description.launch.py`（URDF + 静态 TF 树）
  - 启动 `sky_sentinel_motion/kinematic_driver_node`（唯一仿真运动后端，消除双控冲突）
  - 启动 `sky_sentinel_perception/perception.launch.py`（真实 Gazebo 相机订阅 + `/sky_sentinel/perception/inspect_device` + RViz 标注图/Marker）
  - 启动 `sky_sentinel_mission/inspection_mission.launch.py`（`MultiThreadedExecutor` + `/Odometry` 反馈 + `/sky_sentinel/mission/trigger`）
- **一键运行脚本**：`python3 /workspace/SkySentinel/scripts/run_skysentinel_mission.py`
  - 自动隔离 `ROS_DOMAIN_ID`、`ROS_LOCALHOST_ONLY=1` 与 `GAZEBO_MASTER_URI`，启动 Gazebo、spawn 无人机、校验全部服务/相机帧就绪、触发连续多设备巡检、归档报告，并在退出时仅回收自身进程组（不使用宽泛 `pkill`）。
- **科幻工业风 RViz2 配置**：`drone_ws/src/sky_sentinel_mission/rviz/skysentinel_full_mission.rviz`（深色背景 `#0f151b`、RobotModel、TF、青色规划路径、青/绿/红/橙设备状态 Marker、标注相机 HUD）。

## 3. Underlay 复用与隔离边界

| 能力 | 来源 | 集成方式 |
|---|---|---|
| Mode A（FUEL / Frontier / Kinodynamic A* / B-spline） | Underlay `mid360-uav-sim`（只读） | `sky_sentinel_exploration` 适配与监督 |
| Mode B（FAST-LIO2 / OctoMap / 分层全局规划 / APF） | Underlay `mid360-uav-sim`（只读） | `sky_sentinel_mapping` / `sky_sentinel_navigation` 封装与版本仲裁 |
| `iris_mid360.sdf` 与 `iris` 网格（BSD-3-Clause） | Underlay `PX4-Autopilot`（只读） | `sky_sentinel_description` 提供对应 URDF/Xacro 与外参真相源，不重复拷贝网格 |
| 真实相机流与 `/camera/capture` | Underlay `libgazebo_ros_camera.so` / `my_mission` | `sky_sentinel_perception/CameraAdapter` 订阅并可选联动 |
