# SkySentinel 文档导航

## 1. 当前权威架构文档（以实际源码为准）

- [系统总体架构（含图一：总体架构图）](architecture/overview.md)
- [10 个 Package 架构、依赖矩阵与配置规范](architecture/package_architecture.md)
- [运行时数据流（含图二：源码级数据流图与 ROS 2 接口表）](architecture/runtime_dataflow.md)
- [Motion 运动控制完整生命周期（含图三：控制与 AbortPhase 状态图）](architecture/motion_lifecycle.md)
- [Navigation 自主导航生命周期](architecture/navigation_lifecycle.md)
- [Mission 巡检任务生命周期](architecture/mission_lifecycle.md)
- [关键架构决策记录（ADR）](architecture/architecture_decisions.md)

## 2. 使用与接口指南

- [快速构建与启动指南](guides/quickstart.md)
- [ROS 2 契约接口说明](interfaces/ros2_interfaces.md)
- [地面站 REST / SSE 接口](interfaces/ground_station_api.md)
- [统一部署与运行指南](deployment/SkySentinel_Deployment_Guide.md)
- [仓库清理报告](development/repository_cleanup_report.md)
- [当前状态与未解决事项](roadmap/current_status.md)
- [变更记录（CHANGELOG）](../CHANGELOG.md)

## 3. 阶段验收与历史实验证据（完整保留）

> 以下报告记录各阶段仿真、PX4 SITL 联调与失败修复证据，均保留原始数据不删除。

- **Phase 2（PX4 SITL 集成）**：[Phase 2 SITL 验收报告](validation/Phase2_sitl_acceptance_report.md)
- **M6（系统集成）**：[M6 最终验收报告](validation/M6_final_acceptance_report.md) · [工程治理巩固报告](validation/engineering_consolidation_report.md)
- **M5（自主巡检闭环）**：[M5 巡检验收报告](validation/M5_acceptance_report.md)
- **M4（视觉感知）**：[M4 感知验收报告](validation/M4_acceptance_report.md)
- **M3（探索到导航闭环）**：[M3 验收报告](validation/M3_acceptance_report.md)
- **M2（三维规划与避障）**：[M2 Final 验收报告](validation/M2_Final_acceptance_report.md) · [M2 验收报告](validation/M2_acceptance_report.md) · [M2 地图交接报告](validation/M2_map_handoff_report.md)
- **M1（Mode A 探索复用）**：[M1 验收报告](validation/M1_acceptance_report.md)
- **M0.4–M0.6（场景、定位与受控运动）**：[M0.6.3 SITL 验收报告](validation/M0.6.3_acceptance_report.md) · [M0.6.2 受控运动验收报告](validation/M0.6.2_acceptance_report.md) · [M0.6.1-R2 定位根因分析](validation/M0.6.1-R2_localization_root_cause.md) · [M0.6.1-R1 静态审计](validation/M0.6.1-R1_localization_report.md) · [M0.5 仿真接入验收](validation/M0.5_acceptance_report.md) · [M0.4 几何审计](validation/M0.4_geometry_audit.md)

## 3. GCS 系列与系统集成

- [GCS 文档入口](gcs/README.md)
- [GCS-3 R3 最终验证](validation/GCS-3_R3_final_validation.md)
- [GCS-4 系统集成验收](validation/GCS-4_acceptance_report.md)
- [系统架构 GCS-4 基线](architecture/SkySentinel_System_Architecture.md)
