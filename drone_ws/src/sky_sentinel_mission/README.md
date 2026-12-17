# `sky_sentinel_mission`

## 1. 模块职责

`sky_sentinel_mission` 是 SkySentinel 最顶层的业务编排层，负责：

- 探索 → 地图交接 → 导航任务生命周期管理（`MissionLifecycle`）；
- 多目标工业设备巡检调度（优先级排序、去重、暂停/恢复/取消、断点持久化）；
- 单设备完整巡检生命周期（`PENDING → NAVIGATING → ARRIVED → ALIGNING → CAPTURING → PERCEIVING → EVALUATING → COMPLETED`）及有界重试；
- 观察位姿规划（`ObservationPlanner`）与结构化巡检报告生成（JSON + Markdown/HTML）；
- 全系统统一启动入口（`skysentinel_full_system.launch.py`）与 RViz2 任务态势可视化。

## 2. 在系统中的位置

```text
Mission (sky_sentinel_mission)
  ├── Navigation (sky_sentinel_navigation)  ── 规划三维路径
  ├── Motion (sky_sentinel_motion)          ── 通过 /sky_sentinel/motion/* 执行运动
  └── Perception (sky_sentinel_perception)  ── 通过 /sky_sentinel/perception/inspect_device 视觉识别
```

**边界红线**：Mission 严禁直接发布 `/planning/pos_cmd` 或 `/fmu/in/*`，所有运动必须经由 `sky_sentinel_motion`。

## 3. 内部目录结构

```text
sky_sentinel_mission/
├── config/                    # mission_default.yaml, inspection_mission_default.yaml, sitl_inspection_mission.yaml
├── launch/                    # mission.launch.py, inspection_mission.launch.py, skysentinel_full_system.launch.py
├── rviz/                      # skysentinel_full_mission.rviz
└── sky_sentinel_mission/
    ├── core/                  # 零 ROS 依赖：lifecycle.py, inspection_models.py, inspection_scheduler.py, observation_planner.py, report_generator.py
    ├── application/           # inspection_executor.py (DeviceInspectionExecutor, InspectionMissionEngine)
    └── ros_interface/         # mission_orchestrator_node.py, inspection_mission_node.py, visualizer.py
```

## 4. 核心业务流程

1. 加载巡检目标清单并由 `InspectionScheduler` 规划访问顺序；
2. 对每个设备依次调用 `MissionNavigator` 规划路线、调用 `sky_sentinel_motion` 执行导航与观察角对准；
3. 到达后调用 `sky_sentinel_perception` 采集图像与识别状态，依据结果记录正常/异常或触发有界重试/跳过；
4. 全部完成后自主返航并生成可追溯至原始图与标注图的巡检报告。

## 5. 对外接口

- **Executables**：`mission_orchestrator_node`、`inspection_mission_node`
- **Services**：`/sky_sentinel/mission/trigger`（`sky_sentinel_msgs/srv/TriggerMission`）
- **Publishes**：`/sky_sentinel/mission/summary`（`sky_sentinel_msgs/msg/MissionSummary`）、RViz 态势覆盖层

## 6. 依赖关系

- 依赖：`sky_sentinel_msgs`、`sky_sentinel_navigation`、`sky_sentinel_perception`、`sky_sentinel_motion`、`sky_sentinel_description`。

## 7. 独立构建、启动与测试

```bash
colcon build --packages-select sky_sentinel_mission
ros2 launch sky_sentinel_mission skysentinel_full_system.launch.py
python3 -m pytest -q tests/m5/test_inspection_mission.py tests/m3/test_mission.py tests/phase1/test_mission_and_exploration.py
```
