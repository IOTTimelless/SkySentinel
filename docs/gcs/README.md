# GCS 文档

- 项目设计书：project_design.md
- 原型移交：prototype_handoff.md
- GCS-1 验收协议：GCS-1_acceptance_protocol.md
- [地面站 REST / SSE 接口](../interfaces/ground_station_api.md)

GCS-0 prototype 是视觉参考，正式运行链路为 `frontend → gateway → ROS 2`。

## GCS-2

- [地面站启动与操作](../../apps/ground_station/README.md)
- [控制闭环验收及当前限制](../validation/GCS-2_acceptance_report.md)
- [ROS 2 类型与接口](../interfaces/ros2_interfaces.md)

浏览器通过 REST 预览并确认航线，通过 SSE 接收真实状态。Gateway 将选点交给 Navigation 的 `PlanRoute`，保留 30 秒的一次性计划，并检查地图版本、当前位姿和 Motion 路径版本。Motion 独占 Gazebo 运动执行。任务指令经过 Mission，Mode A 接入已有 Exploration 服务。Gateway 只能在显式启用的 KINEMATIC 模式下提交控制请求。

## GCS-3 与 GCS-4

- [GCS-3 R3 最终验证](../validation/GCS-3_R3_final_validation.md)
- [GCS-4 系统集成验收](../validation/GCS-4_acceptance_report.md)
- [GCS-4 部署指南](../deployment/SkySentinel_Deployment_Guide.md)

GCS-3 在 KINEMATIC 范围内补齐了 RGB、视觉识别、媒体归档、人工复核、报告和 SSE 事件流。GCS-4（KINEMATIC 边界）已于 2026-12-23 验证全部 5 个 Mode A 节点干净退出（`0`）并标记为 `PASS`；PX4 SITL、ARM、Offboard 与真机飞行不属于 GCS-4 验收范围。

新增的生命周期与归档保证见 [系统架构](../architecture/SkySentinel_System_Architecture.md) 和 [部署指南](../deployment/SkySentinel_Deployment_Guide.md)。完整逐项状态以 [GCS-4 验收报告](../validation/GCS-4_acceptance_report.md) 及 [验收矩阵](../validation/evidence/gcs4/final_coverage_matrix_20261222.json) 为准。
