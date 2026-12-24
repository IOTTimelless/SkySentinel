# 当前状态与技术债务

更新时间：2026-12-24（以当前 checkout 与 `skysentinel-dev` 实测为准）

## GCS 2.1 当前状态

- 已新增真实日志分析、归档、时序曲线、历史回放与诊断中心；实际 Zone C 巡检、Zone A 交接后的两航点任务和 AWS 仓储连续浏览器任务已有证据。
- 阶段验收为 PARTIAL：Zone A 退避重试交接与同场景巡检、Zone C 切换巡检、AWS 仓储切换及 Flight Log 浏览器全项已通过实测；遗留旧版 `run_tests.sh --tier L3` 与 `--resident` 默认入口未对齐、跨源 rosbag 同步、完整历史规划及媒体联动，以及未授权的 L4 PX4 SITL（NOT RUN）。
- 详细实测数据、证据路径和缺口见 [GCS 2.1 验收](../validation/GCS-2.1_acceptance_report.md)。

## 已确认（本轮实测通过）

- 10 个正式 ROS 2 package 位于 `drone_ws/src`，在 `skysentinel-dev` 构建通过；P2-Final 全量依赖重编译 8/8 通过（`8.66s`），`sky_sentinel_mapping` C++ gtest `6/6` 通过。
- L0 静态与工程一致性检查通过；L1 无 ROS 纯 Python 测试 `33/33` 文件、`189 passed`；L2 ROS 2 集成测试 `13` 文件、`43 passed`。
- GCS-1 至 GCS-4（KINEMATIC 边界）全部验收 `PASS`（2026-12-23 验证全部 5 个 Mode A 节点干净退出 `0`）。
- P0（质量与分层测试基线）、P1（`core/` 解耦与配置 SSOT）、P2（并发安全、端到端 `mission_id` 关联与 C++ 析构/边界防护）及 P3（仓库精简与文档治理）均已落地本地提交。
- P2-Final 10 分钟隔离验收（`605.1s`）：3/3 自动巡检 `COMPLETED`、混合生命周期稳定性 `PASS`、SQLite `issues=[]`；Gateway 重启触发 fail-closed supervisor 停止子仿真栈后独立 Gateway 如实报告 `ok=false`。

## 未运行 / 未声称（NOT RUN / OUT_OF_SCOPE）

- **全栈连续在线 10 分钟**：`NOT RUN`（P2-Final 605.1s 测试中途因 Gateway 重启验证触发 fail-closed 停栈，后续仅运行独立 Gateway）。
- **60 分钟连续长稳 soak**：`OUT_OF_SCOPE`。
- 全新系统 / 无预构建 Underlay 的从零复现（`NOT RUN`：Underlay 仍是外部只读前提）。
- 本轮治理后的在线全廊 Mode A（FUEL）+ PX4 SITL 同轮长时联飞（`NOT RUN`；历史 5 目标 PX4 SITL 巡检证据见 `docs/validation/Phase2_sitl_acceptance_report.md`）。
- 连续不剪辑 RViz2 GUI 录屏（`NOT RUN`：当前容器无 X11 显示环境）。

## 技术债务

1. `InspectionMissionNode` 仍内联实例化 `MissionNavigator`，未全部经由 `RoutePlannerNode`；长耗时服务仍为 `.srv` 而非 `.action`（已通过 quick-accept + 后台工作线程缓解）。
2. `camera_init <-> world` 坐标转换辅助函数仍在 4 处模块中独立存在。
3. `UnifiedSITLMotionNode` 中的 `px4-listener` 轮询仍使用短超时子进程，后续可进一步向纯 ROS 2 uORB 话题迁移以降低锁持有时间。
4. 根项目 `LICENSE` 属于法律选择，需项目所有者确认后添加；第三方许可证清单在 `sky_sentinel_description/THIRD_PARTY_LICENSES.md` 中持续维护。
