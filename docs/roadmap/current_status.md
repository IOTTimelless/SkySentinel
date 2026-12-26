# 当前状态与技术债务

更新时间：2026-12-26（以当前 checkout 与 `skysentinel-dev` 实测为准）

## 已确认（本轮实测通过）

- 11 个正式 ROS 2 package 位于 `drone_ws/src`（10 个核心业务/资产包 + `sky_sentinel_gcs_core`），在 `skysentinel-dev` 构建通过；P2-Final 全量依赖重编译 8/8 通过（`8.66s`），`sky_sentinel_mapping` C++ gtest `6/6` 通过，`test_gcs_core` `10/10` 通过。
- L0 静态与工程一致性检查通过；L1 无 ROS 纯 Python 测试 **`41/41` 文件、`230 passed`**（补齐 `test_gateway_context_and_diagnostics.py`、`test_native_explorer.py` 与 `test_gateway_refactor.py`）；L2 ROS 2 集成测试 `13` 文件、`43 passed in 12.84s`；L3 `zone_c_inspection` 健康门禁 `PASS`（`41s`）。
- **L4 PX4 SITL 仿真验收（非真机验收）**：默认 `./scripts/run_tests.sh --tier L4` 保持 `BLOCKED (exit 4)`；显式 `SKY_SENTINEL_RUN_L4=1` 通过 [`scripts/l4_sitl_acceptance.py`](../../scripts/l4_sitl_acceptance.py) 完成 Zone C `PT1–PT5` 完整闭环（`COMPLETED`，`5/5` 零重试，`returned_home=true`，`final_arming_state=1`）与运行态单一控制源检查，Zone A（`03_26_06.ulg`，含 `SETTLING_ALTITUDE` 自动降回认证层）与 Zone C（`05_01_54.ulg`）ULog 自动化审计均 `pass: true`（详见 [`L4_sitl_acceptance_report.md`](../validation/L4_sitl_acceptance_report.md)）。
- GCS-1 至 GCS-4（KINEMATIC 边界）全部验收 `PASS`（2026-12-23 验证全部 5 个 Mode A 节点干净退出 `0`）。
- P0（质量与分层测试基线）、P1（`core/` 解耦与配置 SSOT）、P2（并发安全、端到端 `mission_id` 关联与 C++ 析构/边界防护）及 P3（仓库精简与文档治理）均已落地本地提交。
- P2-Final 10 分钟隔离验收（`605.1s`）：3/3 自动巡检 `COMPLETED`、混合生命周期稳定性 `PASS`、SQLite `issues=[]`；Gateway 重启触发 fail-closed supervisor 停止子仿真栈后独立 Gateway 如实报告 `ok=false`。

## 未运行 / 未声称（NOT RUN / OUT_OF_SCOPE）

- **真机硬件 / 物理飞行**：`NOT RUN / OUT_OF_SCOPE`（`enable_real_control` 保持 `false`）。
- **L4 本轮实时故障注入重跑**：`NOT RUN`（历史证据见 `docs/validation/Phase2_sitl_acceptance_report.md` 与 `docs/validation/M0.6.3_acceptance_report.md`）。
- **全栈连续在线 10 分钟**：`NOT RUN`（P2-Final 605.1s 测试中途因 Gateway 重启验证触发 fail-closed 停栈，后续仅运行独立 Gateway）。
- **60 分钟连续长稳 soak**：`OUT_OF_SCOPE`。
- 全新系统 / 无预构建 Underlay 的从零复现（`NOT RUN`：Underlay 仍是外部只读前提）。
- 连续不剪辑 RViz2 GUI 录屏（`NOT RUN`）。

## 技术债务

1. `InspectionMissionNode` 仍内联实例化 `MissionNavigator`，未全部经由 `RoutePlannerNode`；长耗时服务仍为 `.srv` 而非 `.action`（已通过 quick-accept + 后台工作线程缓解）。
2. `camera_init <-> world` 坐标转换辅助函数仍在 4 处模块中独立存在。
3. `UnifiedSITLMotionNode` 中的 `px4-listener` 轮询仍使用短超时子进程，后续可进一步向纯 ROS 2 uORB 话题迁移以降低锁持有时间。
4. 根项目 `LICENSE` 属于法律选择，需项目所有者确认后添加；第三方许可证清单在 `sky_sentinel_description/THIRD_PARTY_LICENSES.md` 中持续维护。
