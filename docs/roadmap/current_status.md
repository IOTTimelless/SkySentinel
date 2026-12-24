# 当前状态与技术债务

更新时间：2026-12-24（以当前 checkout 与 `skysentinel-dev` 实测为准）

## GCS 2.2 当前状态（2026-12-24）

- **Flight Log 全量 ULog 标准化（`5fc7b4c` 及当前工作区增强）**：在线记录、导入、归档、解析与前端分析已彻底淘汰 JSONL，统一为 PX4 ULog v1 二进制格式（`.ulg`）；支持 `96 MiB` 自动分卷、按巡检/航线/探索任务活动即时分段封存归档（无需停止仿真即可见 `.ulg`）、中文去重事件摘要、`limit=0` 完整精度 CSV/JSON 导出、`format=ulg` 下载与 `.ulg.lock` 崩溃恢复。`pyulog 1.4.0` 解析校验通过；`tests/gcs/test_flight_log.py` 在容器内 `7/7` 通过；`L0` 静态一致性检查通过。
- **L3 入口与统一启动**：`scripts/run_tests.sh --tier L3` 已在 `9622282` 中与 Resident Gateway / Bridge 架构对齐；根目录 `./start.sh` 与 `./stop.sh` 为唯一推荐启动/停止入口（默认 `http://127.0.0.1:8769`）。
- **GCS 2.1 历史验证**：实际 Zone C 巡检、Zone A 退避重试交接与两航点任务、AWS 仓储连续浏览器任务及 Flight Log 浏览器全项已通过实测；详细数据见 [GCS 2.1 验收](../validation/GCS-2.1_acceptance_report.md)。
- **平台级 P0–P7 升级路线**：全栈审计与分阶段实施计划已批准，待按序收敛 P1（统一时间域与坐标系变换中心）、P2（Gateway 与前端渐进解耦）、P3（ROS 2 Action 迁移与边界深化）、P4（15 项故障注入与长稳压测）、P5（五维算法量化评估体系）、P6（Dockerfile 与依赖锁定）与 P7（全量分层测试与文档收口）。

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
