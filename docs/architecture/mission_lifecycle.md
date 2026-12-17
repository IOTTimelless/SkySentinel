# Mission 自主巡检任务生命周期

> 源码目录：`drone_ws/src/sky_sentinel_mission/sky_sentinel_mission/`

## 1. 任务与单设备巡检生命周期图

```mermaid
stateDiagram-v2
  [*] --> PENDING
  PENDING --> NAVIGATING : InspectionScheduler 选定目标 + MissionNavigator 规划路线
  NAVIGATING --> ARRIVED : MotionStatus.goal_status == REACHED
  NAVIGATING --> NAVIGATION_FAILED : 规划失败 / 路径不可达 / 超时
  ARRIVED --> ALIGNING : ObservationPlanner 校验距离/FOV/偏航角并发送对准指令
  ALIGNING --> CAPTURING : 对准收敛
  ALIGNING --> ALIGNMENT_FAILED : 偏航/距离调整超限
  CAPTURING --> PERCEIVING : 调用 /sky_sentinel/perception/inspect_device
  CAPTURING --> CAPTURE_FAILED : 相机超时或无帧
  PERCEIVING --> EVALUATING : 收到 PerceptionResult (质量门禁 + 检测 + 状态 + 异常)
  PERCEIVING --> IMAGE_QUALITY_FAILED : quality_status == IMAGE_QUALITY_LOW
  PERCEIVING --> PERCEPTION_FAILED : 识别失败或超时
  EVALUATING --> COMPLETED : NORMAL (记录结果)
  EVALUATING --> ANOMALY_DETECTED : ABNORMAL (保存原始图+标注图证据)
  EVALUATING --> RETRYING : UNKNOWN / 低质量 且 retry_count < retry_limit
  IMAGE_QUALITY_FAILED --> RETRYING : 有限微调观察位重试
  ALIGNMENT_FAILED --> RETRYING : 有限重试
  RETRYING --> ALIGNING : 调整观察偏移
  RETRYING --> SKIPPED : 达到 retry_limit 上限
  NAVIGATION_FAILED --> SKIPPED : 按策略跳过当前目标
  PERCEPTION_FAILED --> SKIPPED : 按策略记录失败并继续
  COMPLETED --> [*]
  ANOMALY_DETECTED --> [*]
  SKIPPED --> [*]
```

## 2. 巡检链路 10 问（源码实证）

| # | 问题 | 源码实证答案 |
|---|---|---|
| 1 | **巡检任务如何创建？** | 通过 `inspection_mission_default.yaml` / `sitl_inspection_mission.yaml` 加载 `InspectionTargetSpec` 列表，外部经由 `/sky_sentinel/mission/trigger`（`TriggerMission.srv`，`command="START"`）触发 `InspectionMissionNode`；探索→导航阶段编排由 `MissionOrchestratorNode` + `core/lifecycle.py` 管理。 |
| 2 | **如何决定巡检顺序？** | `InspectionScheduler`（`core/inspection_scheduler.py`）按目标优先级与最近邻距离进行排序，同时执行 `device_id` 去重，防止同一设备被重复执行。 |
| 3 | **如何向 Navigation 请求移动？** | `InspectionMissionNode._fly_segment_unified()` 调用 `MissionNavigator.plan_route()` 生成带净空复核的 `PlannedMissionRoute`，再通过 `/sky_sentinel/motion/execute_path` 交给 Motion 执行（Mission **严禁**发布 `/planning/pos_cmd` 或 `/fmu/in/*`）。 |
| 4 | **如何判断抵达设备观察位？** | 监听 `/sky_sentinel/motion/status` 确认 `goal_status == 'REACHED'`，再由 `ObservationPlanner`（`core/observation_planner.py`）校验距离与相机朝向偏差，必要时下发微调对准。 |
| 5 | **如何触发 Perception？** | `InspectionMissionNode.call_perception()` 通过 ROS 2 Service `/sky_sentinel/perception/inspect_device`（`InspectDevice.srv`）同步触发 `SkySentinelPerceptionNode`，严禁使用 Ground Truth 伪造结果。 |
| 6 | **如何处理 `UNKNOWN` 和识别失败？** | `DeviceInspectionExecutor`（`application/inspection_executor.py`）将 `UNKNOWN` / `IMAGE_QUALITY_LOW` 路由至有界重试，绝不默认判为 `NORMAL`；重试耗尽后如实记录为 `PERCEPTION_FAILED` 或 `SKIPPED`。 |
| 7 | **如何执行重试？** | 每个目标受 `retry_limit` 与单步超时约束，由 `ObservationPlanner` 计算有限观察位微调偏移后重新对准采集，保证不会无限循环。 |
| 8 | **如何记录设备巡检结果？** | 每个设备生成 `DeviceInspectionOutcome`（含 `device_id`、状态、异常类型、置信度、原始图与标注图路径、重试次数与失败原因），最终由 `InspectionReportGenerator`（`core/report_generator.py`）输出结构化 JSON + Markdown/HTML 巡检报告，并通过 `/sky_sentinel/mission/summary` 发布。 |
| 9 | **如何处理取消、暂停和断点恢复？** | `TriggerMission.srv` 支持 `PAUSE`、`RESUME`、`CANCEL`：暂停时挂起调度循环而不提前返航；`InspectionScheduler` 支持 Checkpoint 状态持久化，异常中断后可恢复未完成目标；取消时立即向 Motion 发送安全中止/返航指令。 |
| 10 | **如何完成全部巡检并自主返航？** | `InspectionMissionEngine` 在全部目标进入终态后，规划返航路径回到起飞点，通过 `/sky_sentinel/motion/command` 执行 `LAND`，依据真实 `MotionStatus.landed` 与 `armed==False` 确认返航上锁完成并生成最终报告。 |
