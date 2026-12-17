# SkySentinel M5 — 自主工业巡检任务系统架构文档

> **历史阶段文档**：本文记录 M5 阶段 `sky_sentinel_mission` 模块设计；当前总体架构唯一入口见 [`overview.md`](overview.md)。

## 1. 总体架构

M5 在现有正式 ROS 2 Package `sky_sentinel_mission` 中演进建设，未创建空包、未把核心调度逻辑寄生在 `scripts/` 中，也未绕过统一运动接口直接瞬移 Gazebo 模型。

```mermaid
flowchart TB
  CFG["config/inspection_mission_default.yaml<br/>(多设备清单/优先级/超时/重试上限)"] --> SCHED["InspectionScheduler<br/>(优先级+最近邻排序/去重/暂停取消/Checkpoint)"]
  SCHED --> EXEC["DeviceInspectionExecutor<br/>(17态单设备反馈驱动生命周期)"]
  OBS["ObservationPlanner<br/>(朝向计算/FOV距离检查/有限微调重试)"] --> EXEC
  EXEC -->|world->camera_init /planning/pos_cmd| MOT["sky_sentinel_motion<br/>kinematic_driver_node (唯一运动后端)"]
  MOT -->|/Odometry 实际位姿反馈| EXEC
  EXEC -->|/sky_sentinel/perception/inspect_device| PERC["sky_sentinel_perception<br/>SkySentinelPerceptionNode (M4)"]
  PERC -->|PerceptionResult + 原图/标注图| EXEC
  EXEC --> ENG["InspectionMissionEngine<br/>(多目标编排 + 自主返航)"]
  ENG --> REP["InspectionReportGenerator<br/>(JSON / Markdown / HTML 报告)"]
```

## 2. 模块清单与职责

| 模块文件 | 核心类 | 职责 |
|---|---|---|
| `inspection_models.py` | `DeviceLifecycleState`, `InspectionTargetSpec`, `DeviceInspectionOutcome`, `InspectionMissionReport` | 17 态单设备生命周期与任务汇总类型定义 |
| `inspection_scheduler.py` | `InspectionScheduler` | 优先级 + 最近邻调度、防重复、暂停/恢复/取消、检查点落盘与中断恢复 |
| `observation_planner.py` | `ObservationPlanner` | 观察位姿朝向计算、FOV/距离验证、低质量/识别失败时的有限次数微调 |
| `inspection_executor.py` | `DeviceInspectionExecutor`, `InspectionMissionEngine` | 反馈驱动单设备状态机（超时与重试上限保护）+ 多设备巡检与自主返航 |
| `report_generator.py` | `InspectionReportGenerator` | 生成统计严格一致、可追溯原始/标注图的 JSON、Markdown 与 HTML 巡检报告 |
| `inspection_mission_node.py` | `InspectionMissionNode` | 正式 ROS 2 节点（`MultiThreadedExecutor` + `/Odometry` 反馈 + `/planning/pos_cmd` + `/sky_sentinel/mission/trigger` + RViz Marker） |

## 3. 单设备生命周期状态机

- **正常主路径**：`PENDING → NAVIGATING → ARRIVED → ALIGNING → CAPTURING → PERCEIVING → EVALUATING → COMPLETED`（或异常检出 `ANOMALY_DETECTED`）。
- **异常与恢复路径**：`NAVIGATION_FAILED`、`ALIGNMENT_FAILED`、`CAPTURE_FAILED`、`IMAGE_QUALITY_FAILED`、`PERCEPTION_FAILED`、`RETRYING`、`SKIPPED`、`ABORTED`。
- **防无限循环保障**：每个设备均受 `retry_limit` 与 `timeout_sec` 双重硬上限约束。
