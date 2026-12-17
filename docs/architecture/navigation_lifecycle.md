# Navigation 自主导航生命周期

> 源码目录：`drone_ws/src/sky_sentinel_navigation/sky_sentinel_navigation/`

## 1. 导航生命周期图

```mermaid
flowchart TB
  SNAP["版本化 OctoMap 快照 (.bt + .json)\nsky_sentinel_mapping/core/snapshot.py"] --> VOL["三态体素地图 Volume (UNKNOWN=0, FREE=1, OCCUPIED=2)\n+ 3D EDT 安全净空计算"]
  VOL --> NAV["MissionNavigator.plan_route()\napplication/mission_navigator.py"]
  NAV --> LP["LayeredPlannerAdapter\nadapters/global_planner.py\n(复用 Underlay layered_global_planner)"]
  LP --> ARB["RouteArbitrator\ncore/route_arbitrator.py\n(扫掠球体净空复核 + 版本号单调仲裁)"]
  ARB -->|"版本过期或净空不足"| REJ["拒绝过期/不安全路径"]
  ARB -->|"有效新版本 path_revision++"| MOT["提交给 Motion\n/sky_sentinel/motion/execute_path"]
  MOT --> MON["CorridorMonitor\ncore/corridor_monitor.py\n(动态障碍监测)"]
  MON -->|"走廊受阻"| REVOKE["撤销旧路径 + 递增 map_version\n触发重规划 / BoundedRecovery / Local APF"]
  REVOKE --> NAV
  MOT -->|"真实 MotionStatus.goal_status==REACHED"| DONE["导航段到达确认"]
```

## 2. 导航链路 8 问（源码实证）

| # | 问题 | 源码实证答案 |
|---|---|---|
| 1 | **Exploration 如何向 Navigation 交接地图？** | 探索结束后由 `MapSnapshotNode`（`sky_sentinel_mapping/ros_interface/map_snapshot_node.py`）调用 `/octomap_binary` 并通过 `save_snapshot()` 生成带 SHA-256 `version` 与 `world_from_map_xyz` 元数据的 `.bt/.json` 快照；Navigation 通过 `verify_snapshot_metadata()` + `Volume` 加载。 |
| 2 | **Navigation 如何获得当前位置和目标？** | `InspectionMissionNode` 从 `/Odometry` 获取实时位姿，结合 `ObservationPlanner` 计算的目标观察位，调用 `MissionNavigator.plan_route(start_world, goal_world, ...)`；异步模式则通过 `PlanningWorkerNode` 订阅规划请求。 |
| 3 | **如何生成全局路径？** | `LayeredPlannerAdapter`（`adapters/global_planner.py`）直接复用 Underlay Mode B 的 `layered_global_planner` 与六层高度投影（`HEIGHTS = 1.0..2.25 m`），不重复实现 3D A*。 |
| 4 | **局部避障如何介入？** | `adapters/local_apf.py` 复用 Underlay `local_cost_volume_apf`；若局部卡死或路径近距受阻，由 `core/bounded_recovery.py` 执行有界局部恢复（受步数与安全净空约束）。 |
| 5 | **地图变化后如何撤销旧路径？** | `core/corridor_monitor.py` 检测到当前走廊出现新增占据体素后，更新 `Volume` 与 `map_version`，触发 `RouteArbitrator` 撤销旧路径并向 Motion 提交更高 `path_revision` 或触发 `HOLD/REPLAN`。 |
| 6 | **如何防止旧版本规划结果覆盖新路径？** | `RouteArbitrator`（`core/route_arbitrator.py`）校验规划结果对应的 `map_version` 与 `route_version`，Motion 侧 `UnifiedPathTracker.submit_path()` 进一步强制 `path_revision` 严格递增，任何过期版本均被直接拒绝。 |
| 7 | **Navigation 如何将有效路径交给 Motion？** | `MissionNavigator` 返回带版本号与净空报告的 `PlannedMissionRoute`，由 `InspectionMissionNode._fly_segment_unified()` 封装为 `ExecutePath.srv` 请求发送至 `/sky_sentinel/motion/execute_path`；Navigation 本身**不直接向飞控发控**。 |
| 8 | **如何通过真实运动反馈判断是否到达？** | 上层持续消费 `/sky_sentinel/motion/status`（`MotionStatus`），依据真实 `goal_status == 'REACHED'`、`active_path_revision` 匹配与位置/偏航误差收敛确认到达，不以“规划成功”或“服务返回 accepted”代替到达。 |
