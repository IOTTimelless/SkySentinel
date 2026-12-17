# `sky_sentinel_navigation`

## 1. 模块职责

`sky_sentinel_navigation` 负责三维路径规划适配、净空复核、路径版本仲裁、动态障碍监测、有界局部恢复与异步规划工作节点。**不直接向飞控发布运动控制指令**，仅向 `sky_sentinel_mission` / `sky_sentinel_motion` 输出经校验的路径。

## 2. 在系统中的位置

```text
Mission (sky_sentinel_mission)
  └── Navigation (sky_sentinel_navigation)  <-- 复用 Underlay Mode B 规划与 APF
        ├── Mapping (sky_sentinel_mapping)  (三态体素与 EDT 净空)
        └── Motion (sky_sentinel_motion)    (由上层通过 /sky_sentinel/motion/execute_path 执行)
```

## 3. 内部目录结构

```text
sky_sentinel_navigation/
├── config/                    # navigation_default.yaml
├── launch/                    # navigation.launch.py
└── sky_sentinel_navigation/
    ├── core/                  # bounded_recovery.py, corridor_monitor.py, route_arbitrator.py
    ├── adapters/              # global_planner.py (LayeredPlannerAdapter), local_apf.py (Underlay Mode B 适配)
    ├── application/           # mission_navigator.py (MissionNavigator 多目标规划编排)
    └── ros_interface/         # planning_worker_node.py (ROS 2 异步规划节点)
```

## 4. 核心业务流程

1. 从版本化地图快照加载三态 `Volume`；
2. 通过 `LayeredPlannerAdapter` 调用 Underlay `layered_global_planner` 生成六层全局路径；
3. 由 `RouteArbitrator` 进行净空校验与地图/路径版本号仲裁，拒绝过期规划结果；
4. 遇到动态障碍时由 `corridor_monitor` 触发路径撤销与重规划，必要时调用 `bounded_recovery` / `local_apf`。

## 5. 对外接口

- **Executable**：`planning_worker_node`
- **Python API**：`MissionNavigator`、`LayeredPlannerAdapter`、`RouteArbitrator`、`detect_corridor_obstruction`、`recover`

## 6. 依赖关系

- 依赖：`sky_sentinel_mapping`、Underlay Mode B（`layered_global_planner`、`local_cost_volume_apf`）、标准 ROS 2 消息。
- 严禁依赖 `sky_sentinel_motion` 底层实现或直接发布 `/fmu/in/*`。

## 7. 独立构建、启动与测试

```bash
colcon build --packages-select sky_sentinel_navigation
ros2 launch sky_sentinel_navigation navigation.launch.py
python3 -m pytest -q tests/phase1/test_navigation_package.py tests/phase2/test_mission_navigator.py tests/m2/test_navigation.py
```
