# GCS 文档

- 项目设计书：project_design.md
- 原型移交：prototype_handoff.md
- GCS-1 验收协议：GCS-1_acceptance_protocol.md
- 根规则增量：root_agents_addendum.md

GCS-0 prototype 是视觉参考；GCS-1 正式运行链路为 frontend -> gateway -> ROS 2 只读反馈。

## GCS-2

- [地面站启动与操作](../../apps/ground_station/README.md)
- [控制闭环验收及当前限制](../validation/GCS-2_acceptance_report.md)
- [ROS 2 类型与接口](../interfaces/ros2_interfaces.md)

浏览器通过 REST 预览并确认航线，通过 SSE 接收真实状态。Gateway 将选点交给 Navigation 的 `PlanRoute`，保留 30 秒的一次性计划，并检查地图版本、当前位姿和 Motion 路径版本。Motion 独占 Gazebo 运动执行。任务指令经过 Mission，Mode A 接入已有 Exploration 服务。Gateway 只能在显式启用的 KINEMATIC 模式下提交控制请求。GCS-2 Final 的三类 KINEMATIC 场景、异常门禁和断线恢复证据见验收报告。
