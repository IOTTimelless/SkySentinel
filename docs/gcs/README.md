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


## GCS 2.2（ULog 标准化与实时任务分段）

飞行分析工作区已彻底淘汰在线 JSONL，统一使用纯 Python PX4 ULog v1 二进制格式（`.ulg`）直接写入、归档、导入与分析（零第三方运行期依赖），支持：

- `96 MiB` 自动分卷与同会话关联；
- 巡检/航线/探索活动结束时即时分段封存归档至 SQLite（无需停止仿真即可在地面站看到对应 `.ulg`）；
- 中文去重事件摘要与时间轴跳转、字段搜索、多变量归一化叠加对比、三维轨迹回放；
- SHA-256 完整性校验与完整精度 CSV/JSON/ULog 导出（`limit=0`）；
- `.ulg.lock` PID 校验与尾部截断崩溃恢复。

详细 REST 接口见 [地面站 API](../interfaces/ground_station_api.md)，历史阶段验证见 [GCS 2.1 验收报告](../validation/GCS-2.1_acceptance_report.md)。

CLI 离线解析命令（无需额外安装 `pyulog`）：

```bash
python3 -m apps.ground_station.gateway.flight_log /path/to/flight.ulg --field 'ss_motion[0].x' --start 0 --end 10 --format csv
```

### 地面站全工作区实测截图（GCS 2.2 · Zone C KINEMATIC）

| 飞行监控 | 任务规划 |
|---|---|
| ![飞行监控](../validation/images/gcs22/01_flight_monitor.png) | ![任务规划](../validation/images/gcs22/02_mission_planning.png) |

| 自主探索 | 自动巡检 |
|---|---|
| ![自主探索](../validation/images/gcs22/03_autonomous_exploration.png) | ![自动巡检](../validation/images/gcs22/04_auto_inspection.png) |

| 巡检档案 | 系统管理 |
|---|---|
| ![巡检档案](../validation/images/gcs22/05_inspection_archive.png) | ![系统管理](../validation/images/gcs22/08_system_management.png) |

| 飞行分析（曲线） | 飞行分析（三维回放与事件） |
|---|---|
| ![飞行分析曲线](../validation/images/gcs22/06_flight_log_charts.png) | ![飞行分析三维回放](../validation/images/gcs22/07_flight_log_replay_events.png) |
