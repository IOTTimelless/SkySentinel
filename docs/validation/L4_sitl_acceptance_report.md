# SkySentinel L4 — PX4 SITL 仿真验收报告

> **重要范围声明**：本报告结论仅适用于 **PX4 SITL v1.14.3 + Gazebo Classic 11 + ROS 2 Humble 隔离仿真环境**，**不等同于真机硬件飞行验收**。所有仓库配置保持 `enable_real_control: false`，未连接任何真实无人机或硬件。

- **验收日期**：2026-12-26
- **代码基线**：`main`（HEAD `38b66b4` + 当前未提交工作区 9 个业务/测试改动及本次新增 L4 验收工具）
- **Underlay**：`/workspace/mid360-uav-sim`（保持只读，未修改）
- **总体结论**：
  - **L4 PX4 SITL 仿真验收（Zone C `PT1–PT5` 闭环 + Zone A ULog 审计）**：**PASS**
  - **L0 / L1 / L2 / L3（分层回归）**：**PASS**
  - **未授权默认 L4 门禁（无 `SKY_SENTINEL_RUN_L4=1`）**：**BLOCKED（`exit 4`，按设计 fail-closed 保留）**
  - **真机硬件 / 物理飞行**：**NOT RUN / OUT_OF_SCOPE**

---

## 1. 验收矩阵

| 验收项目 | 状态 | 实测证据与核心指标 |
| --- | --- | --- |
| **L0 静态语法、工程一致性、Shell 语法** | **PASS** | `scripts/run_tests.sh --tier all-ci`（`logs/verify/l4_20261226/final_all_ci_l2.log`） |
| **L1 纯逻辑单元测试 + `test_gcs_core`** | **PASS** | **38 个文件 / `220 passed`**（含 `tests/gcs/test_flightlog_native.py` 及 `tests/m062/` 故障保护单测）+ C++ gtest `test_gcs_core` **`10/10 passed`** |
| **L2 ROS 2 节点与接口集成测试** | **PASS** | **13 个文件 / `43 passed in 12.84s`**（`logs/verify/l4_20261226/final_all_ci_l2.log`） |
| **L3 Gazebo 仿真与健康门禁** | **PASS** | `SKY_SENTINEL_RUN_L3=1 ./scripts/run_tests.sh --tier L3`（`zone_c_inspection`，`41s`，7/7 required sources、5/5 required services，干净停机） |
| **L4 默认授权门禁（无标志位）** | **BLOCKED (`exit 4`)** | `./scripts/run_tests.sh --tier L4` 输出 `BLOCKED` 并返回 `exit 4`，保留 P0 fail-closed 语义 |
| **L4 PX4 SITL — 配置安全锁** | **PASS** | 扫描 23 个 JSON/YAML 配置，`enable_real_control` 全部为 `false`（`violations: []`） |
| **L4 PX4 SITL — Zone C `PT1–PT5` 全程闭环** | **PASS** | `SKY_SENTINEL_RUN_L4=1 ./scripts/run_tests.sh --tier L4`（`zone_c_l4_report_v3.json`，总耗时 `220.42s`）：`COMPLETED`，`5/5` 零重试完成，`failed=0`，`returned_home=true`（`returned_landed_disarmed`） |
| **L4 PX4 SITL — 运行态架构边界** | **PASS** | `ROS_DOMAIN_ID=204` 下 `SITL_CONTROL` 活跃态实测：`/planning/pos_cmd` 无发布者；`/fmu/in/trajectory_setpoint`、`/fmu/in/offboard_control_mode`、`/fmu/in/vehicle_command` 均仅由 `sky_sentinel_sitl_motion_node` 唯一发布，Mission 无越权 |
| **L4 PX4 SITL — Zone C ULog 与 `px4.log` 审计** | **PASS** | `05_01_54.ulg`（21.38 MB）：`neg_dt=0`、`zero_dt=0`、`vision_data_stopped=0`、`cs_ev_pos/hgt=94/94`、`dead_reckoning=0.0s`、`failsafe_during_armed=0`、空中 reset 为空、`timesync_jumps=0`、`final_arming_state=1` |
| **Zone A 最新全程探索 ULog 审计（含 `SETTLING_ALTITUDE`）** | **PASS** | `03_26_06.ulg`（92.21 MB，`logs/verify/l4_20261226/zone_a_ulog_audit.json`）：`neg_dt=0`、`zero_dt=0`、`vision_data_stopped=0`、`cs_ev_pos/hgt=374/374`、`dead_reckoning=0.0s`、`failsafe_during_armed=0`、空中 reset 为空、`timesync_jumps=0`；`route_planner.log` 确认自动降回认证层 `2.43m → 2.21m` → `READY` |
| **L4 本轮新增实时故障注入重跑** | **NOT RUN** | 本轮未重跑实时 PX4 SITL 故障注入脚本（`moving_cancel` / `moving_ev_loss` / `duplicate_source` 等历史证据见 [`Phase2_sitl_acceptance_report.md`](Phase2_sitl_acceptance_report.md) 与 [`M0.6.3_acceptance_report.md`](M0.6.3_acceptance_report.md)） |
| **真机硬件 / 物理飞行** | **NOT RUN / OUT_OF_SCOPE** | 禁止连接真实硬件，`enable_real_control` 保持 `false` |

---

## 2. Zone C `PT1–PT5` 逐点实测结果

任务 ID：`gcs2_193ef7fa641349ce83631d66acc1ca96`  
报告文件：`logs/verify/l4_20261226/zone_c_run_v3/zone_c_inspection_20261226_050148_293763/mission/gcs2_193ef7fa641349ce83631d66acc1ca96_inspection_report.json`  
巡检总耗时：`143.64 s`；状态序列：`IDLE → INSPECTING → RETURNING → COMPLETED`

| 巡检点 | 观测位姿 `(x, y, z, yaw)` | 终态 | 诊断状态 | 重试 | 耗时 (s) |
| --- | --- | --- | --- | ---: | ---: |
| **PT5** | `(15.82, 18.62, 2.06, 0.0)` | `COMPLETED` | `WAYPOINT_OBSERVED` | 0 | 15.43 |
| **PT2** | `(15.82, 17.61, 2.06, 0.0)` | `COMPLETED` | `WAYPOINT_OBSERVED` | 0 | 17.68 |
| **PT3** | `(17.82, 17.61, 2.06, 0.0)` | `COMPLETED` | `WAYPOINT_OBSERVED` | 0 | 20.64 |
| **PT1** | `(13.81, 17.61, 2.06, 0.0)` | `COMPLETED` | `WAYPOINT_OBSERVED` | 0 | 40.94 |
| **PT4** | `(13.81, 18.62, 2.06, 0.0)` | `COMPLETED` | `WAYPOINT_OBSERVED` | 0 | 13.96 |
| **Return Home** | `(15.04, 18.58, 0.98, 0.0)` | `ok=true` | `returned_landed_disarmed` | — | — |

---

## 3. PX4 ULog 自动化审计对比

| 指标 | Zone A（`03_26_06.ulg`） | Zone C L4（`05_01_54.ulg`） | 门禁要求 |
| --- | ---: | ---: | --- |
| `vehicle_visual_odometry` 样本数 | 4,393 | 951 | > 0 |
| `neg_dt` / `zero_dt` | `0` / `0` | `0` / `0` | `0` / `0` |
| `dt` 中位数 / P99 / 最大 (ms) | `100.0` / `116.0` / `304.0` | `100.0` / `208.0` / `308.0` | 观测项 |
| 解锁时长 (s) | 376.23 | 90.52 | > 0 |
| `failsafe_during_armed` | `0` | `0` | `0` |
| 解锁期 `nav_state` | `[4, 14]` | `[4, 14, 18]` | 无异常 failsafe |
| `final_arming_state` | `2`（交接后悬停待命） | `1`（已自动上锁） | Zone C 上锁 |
| `vision_data_stopped`（高电平 / 上升沿） | `0` / `0` | `0` / `0` | `0` / `0` |
| `starting_vision_pos_fusion` 上升沿 | `0`（初始锁存 `1`） | `0`（初始锁存 `1`） | 无空中重融合 |
| `cs_ev_pos` / `cs_ev_hgt` | `374/374` / `374/374` | `94/94` / `94/94` | 全程有效 |
| `cs_inertial_dead_reckoning` 时长 (s) | `0.0` | `0.0` | `0.0` |
| 空中 `xy` / `z` / `heading` reset | `[]` / `[]` / `[]` | `[]` / `[]` / `[]` | 全空 |
| `ekf2_timestamps` 样本 / `neg_dt` / `zero_dt` | `112,479` / `0` / `0` | `26,064` / `0` / `0` | `0` / `0` |
| `px4.log` `timesync_jumps` | `0` | `0` | `0` |

---

## 4. 失败试跑记录（如实保留，未删除）

1. **`zone_c_l4_report.json`（v1，FAIL — 验收脚本路径错配）**：启动、`TAKEOFF → READY_HOVER` 及 `PT1–PT5` manifest 生成均成功，但 `scripts/l4_sitl_acceptance.py` 首版误在 `logs/runtime/` 查找 `session_dir` 和 `manifest`（实际位于 `SKY_SENTINEL_RUNTIME_DIR` 下的 `zone_c_inspection_20261226_045754_800951/`）。已修复为同时检索 `runtime_dir` 与 `logs/runtime/`。
2. **`zone_c_l4_report_v2.json`（v2，FAIL — 检查时机过早）**：在 `IDLE` 态（`TAKEOFF` 之前）检查 `/fmu/in/trajectory_setpoint` 发布者得到 `0` 个。经核实 [px4_adapter.py](../../drone_ws/src/sky_sentinel_motion/sky_sentinel_motion/backends/px4_sitl/px4_adapter.py) 的 `attach_sitl()` 按需创建控制发布者，故在 `IDLE` 态不发布控制话题是正确的 fail-closed 行为。已将检查移至 `READY_HOVER` 之后执行，随后 v3 一次通过。

---

## 5. 复现命令与交付物

```bash
# 默认门禁（未授权时 fail-closed 返回 exit 4）
./scripts/run_tests.sh --tier L4

# 显式授权 PX4 SITL 仿真验收（必须在 skysentinel-dev 容器内）
docker exec -e DISPLAY=:1 -e SKY_SENTINEL_RUN_L4=1 \
  skysentinel-dev bash -lc 'cd /workspace/SkySentinel && source ./scripts/env.sh && ./scripts/run_tests.sh --tier L4'

# 单独审计已有 ULog
python3 scripts/l4_sitl_acceptance.py audit-ulog <path.ulg> --px4-log <px4.log>
```

- 新增验收脚本：[`scripts/l4_sitl_acceptance.py`](../../scripts/l4_sitl_acceptance.py)
- 门禁接入：[`scripts/run_tests.sh`](../../scripts/run_tests.sh)（`run_l4()` 默认保留 `exit 4`，仅 `SKY_SENTINEL_RUN_L4=1` 放行 SITL 仿真）
- 入库轻量证据归档：[`evidence/l4_20261226/`](evidence/l4_20261226/)（含 `zone_c_l4_report_v3.json`、`zone_a_ulog_audit.json`、`gcs2_193ef7fa641349ce83631d66acc1ca96_inspection_report.json`、`zone_c_l4_v3.log`、`final_all_ci_l2.log` 及 `SHA256SUMS`）
- 入库浏览器实测截图：[`images/l4_20261226/`](images/l4_20261226/)（7 张截图 + `SHA256SUMS`，共 `1.3M`）
- 本地原始大文件（gitignored）：`logs/verify/l4_20261226/`（含原始 `.ulg` 与 v1/v2 失败试跑目录）

## 6. 实测关键截图

| 飞行监控（单路机载 RGB 相机） | Zone A 自主探索与地图交接 READY |
| --- | --- |
| ![单路 RGB 相机监控](images/l4_20261226/01_flight_monitor_single_camera.png) | ![Zone A 交接就绪](images/l4_20261226/02_zone_a_handover_ready.png) |

| 交接后免手动下降直接规划 | PX4 ULog 懒加载飞行日志分析 |
| --- | --- |
| ![交接后直接规划](images/l4_20261226/03_zone_a_direct_plan_preview.png) | ![飞行日志分析工作台](images/l4_20261226/04_flight_logs_workbench.png) |

| Zone C `PT1–PT5` 五点规划 | `PT1` 机载相机观测图（自由空间诚实 `UNKNOWN`） |
| --- | --- |
| ![Zone C 五点规划](images/l4_20261226/05_zone_c_5_points_plan.png) | ![PT1 观测标注图](images/l4_20261226/07_zone_c_pt1_annotated.jpg) |
