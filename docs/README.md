# SkySentinel 文档中心

> 阅读说明：本仓库保留 M0–M6、M0.6.x 与 Phase 2 的全部历史实验记录和阶段设计文档。判断**当前代码架构与最新验证状态**时，以“当前权威文档”为准；历史文档仅代表各自对应 Commit 的阶段证据，不覆盖当前架构。

---

## 1. 当前权威文档（阅读入口）

| 文档 | 用途 |
|---|---|
| [`architecture/overview.md`](architecture/overview.md) | **当前总体架构唯一入口**：10 包职责、分层控制权、运行模式与验证边界 |
| [`interfaces/ros2_interfaces.md`](interfaces/ros2_interfaces.md) | **正式 ROS 2 接口契约**：Motion / Mission / Perception 的 Topic、Service 与消息字段 |
| [`guides/quickstart.md`](guides/quickstart.md) | **构建、启动与测试指南**：`build.sh`、`env.sh`、`bringup.sh` 三模式与测试命令 |
| [`roadmap/current_status.md`](roadmap/current_status.md) | **当前状态、NOT RUN 边界与技术债务** |
| [`validation/engineering_consolidation_report.md`](validation/engineering_consolidation_report.md) | **最新工程治理与全量回归报告**（10 包干净构建 + 152 项测试 + `bringup.sh` 三模式验证） |

---

## 2. 统一验收报告入口（M0–M6 & Phase 2）

| 阶段 | 验证模式 | 验收状态 | 验收报告 |
|---|---|---|---|
| **M0.4** | 静态几何 / 净空 / 可观性审计 | **PASS** | [几何审计](validation/M0.4_geometry_audit.md) · [净空报告](validation/M0.4_clearance_report.md) · [拓扑报告](validation/M0.4_topology_report.md) · [LiDAR 可观性](validation/M0.4_lidar_observability.md) |
| **M0.5** | Gazebo + PX4 SITL + FAST-LIO2 静态联调 | **PASS** | [`M0.5_acceptance_report.md`](validation/M0.5_acceptance_report.md) |
| **M0.6.1-R1/R2** | 50 Hz GT 插件、坐标审查、Z 轴根因修复与 PX4 预检 | **PASS** | [R2 对齐结果](validation/M0.6.1-R2_alignment_results.md) · [定位根因](validation/M0.6.1-R2_localization_root_cause.md) · [GT 插件](validation/M0.6.1-R2_ground_truth.md) · [PX4 版本](validation/M0.6.1-R2_px4_version.md) · [安全预检](validation/M0.6.1-R2_preflight.md) |
| **M0.6.2** | 受控运动状态机、PX4 适配与 SafetyGuard | **PASS** (Mock / Observe) | [`M0.6.2_acceptance_report.md`](validation/M0.6.2_acceptance_report.md) |
| **M0.6.3** | A 区受控飞行起降/平移/返航与初版故障保护 | **PX4 SITL**（正常 PASS / 历史整体 BLOCKED） | [`M0.6.3_acceptance_report.md`](validation/M0.6.3_acceptance_report.md) |
| **M1** | Underlay Mode A（FUEL）复用适配与 Mode B 盘点 | **PASS** (Kinematic + SITL Observe) | [`M1_acceptance_report.md`](validation/M1_acceptance_report.md) · [Mode A/B 审计](validation/M1_mode_a_b_audit_and_reuse.md) |
| **M2 / M2-R1 / M2-Final** | OctoMap 地图交接、三态体素、分层规划与 APF 避障 | **PASS** (Kinematic) | [`M2_Final_acceptance_report.md`](validation/M2_Final_acceptance_report.md) · [`M2_R1_acceptance_report.md`](validation/M2_R1_acceptance_report.md) · [`M2_acceptance_report.md`](validation/M2_acceptance_report.md) |
| **M3** | 探索 → 地图交接 → 多目标导航 → 动态障碍重规划 | **PASS** (Kinematic) | [`M3_acceptance_report.md`](validation/M3_acceptance_report.md) |
| **M4** | 工业设备视觉检测、状态与异常识别（66 在线样本） | **PASS** (Gazebo Camera Live) | [`M4_acceptance_report.md`](validation/M4_acceptance_report.md) |
| **M5** | 多设备巡检调度、异常恢复、7 目标巡检与报告 | **PASS** (Kinematic + Live Camera) | [`M5_acceptance_report.md`](validation/M5_acceptance_report.md) · [M5 巡检报告](validation/m5/skysentinel_industrial_inspection_01_inspection_report.md) |
| **M6** | 10 包架构整合、模型资产库与统一 Launch | **PASS**（预建航路；RViz 录屏 `NOT RUN`） | [`M6_final_acceptance_report.md`](validation/M6_final_acceptance_report.md) |
| **Phase 2** | 统一运动契约、5 目标真实 PX4 SITL 巡检与 3 项移动故障保护 | **核心闭环 PASS**（Mode A+SITL 同轮探索与 RViz 录屏 `NOT RUN`） | [`Phase2_sitl_acceptance_report.md`](validation/Phase2_sitl_acceptance_report.md) · [Phase 2 巡检报告](validation/phase2/skysentinel_phase2_sitl_inspection_01_inspection_report.md) |
| **工程治理** | 10 包干净隔离构建、152 项回归、CI 与 `bringup.sh` 三模式验证 | **PASS** | [`engineering_consolidation_report.md`](validation/engineering_consolidation_report.md) |

---

## 3. 历史阶段设计与开发记录（归档）

以下文档保留各里程碑演进过程与审计背景，**不覆盖**当前权威架构 [`architecture/overview.md`](architecture/overview.md)：

- **架构与审计历史**：
  - [软件工程架构审计与改造蓝图](architecture/SkySentinel_software_architecture_audit.md)
  - [Phase 1 核心业务代码归位验收报告](architecture/phase1_refactor_report.md)
  - [机器人描述与工业模型资产架构设计](architecture/SkySentinel_model_asset_architecture.md)
  - [M2 Mode B 源码审计](architecture/M2_mode_b_audit.md) · [M3 自主任务架构](architecture/M3_autonomy_architecture.md) · [M4 感知架构](architecture/M4_perception_architecture.md) · [M5 巡检任务架构](architecture/M5_inspection_mission_architecture.md) · [M6 系统架构](architecture/M6_system_architecture.md) · [Phase 2 SITL 集成架构](architecture/Phase2_sitl_integration_architecture.md)
- **早期开发记录与场景构建**：[`development/`](development/)（M0.1–M0.5 场景、工业设备资产、障碍物设计与截图）。
- **原始项目设计书**：[`SkySentinel_Project_Design_Book_V1.0.pdf`](SkySentinel_Project_Design_Book_V1.0.pdf)（初始愿景参考）。
