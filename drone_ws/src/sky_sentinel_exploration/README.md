# `sky_sentinel_exploration`

## 1. 模块职责

`sky_sentinel_exploration` 负责对 Underlay Mode A（FUEL）自主探索链进行业务监督、区域覆盖率统计、控制权隔离审计与探索终止条件判定，不重复实现 FUEL / FrontierFinder / LKH TSP / Kinodynamic A* / B-spline 核心算法。

## 2. 在系统中的位置

位于 `sky_sentinel_mission` 下游，与 Underlay Mode A 协同完成未知工业管廊探索，并在满足覆盖/时间条件后触发向 `sky_sentinel_mapping` / `sky_sentinel_navigation` 的地图交接。

## 3. 内部目录结构

```text
sky_sentinel_exploration/
├── config/                    # mode_a_tunnel.yaml
├── launch/                    # mode_a_exploration.launch.py
└── sky_sentinel_exploration/
    ├── core/                  # 零 ROS 依赖：control_isolation.py, termination_policy.py, tunnel_zones.py
    └── ros_interface/         # exploration_supervisor.py (ModeAExplorationSupervisor 节点)
```

## 4. 核心业务流程

1. 监督 FUEL 探索轨迹与体素地图推进；
2. 统计管廊各功能分区覆盖率（`ExplorationCoverageTracker`）；
3. 持续校验探索阶段运动控制权隔离（`audit_control_isolation`）；
4. 依据覆盖率、停滞时间与上限阈值由 `TerminationEvaluator` 判定探索终止。

## 5. 对外接口

- **Executable**：`exploration_supervisor`
- **Python API**：`ExplorationCoverageTracker`、`TerminationEvaluator`、`audit_control_isolation`

## 6. 依赖关系

- 依赖：Underlay Mode A（`exploration_manager`、`quadrotor_msgs`）、`sky_sentinel_mapping`、标准 ROS 2 消息。

## 7. 独立构建、启动与测试

```bash
colcon build --packages-select sky_sentinel_exploration
ros2 launch sky_sentinel_exploration mode_a_exploration.launch.py
python3 -m pytest -q tests/m1/test_mode_a_integration.py tests/phase1/test_mission_and_exploration.py
```
