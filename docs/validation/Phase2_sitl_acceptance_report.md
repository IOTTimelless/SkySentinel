# SkySentinel Phase 2 — PX4 SITL 全链路自主巡检最终验收报告

> 严格区分 **PASS**、**BLOCKED**、**NOT RUN** 与 **STATIC VERIFIED**，完整保留失败实验与真实遥测证据，不以 Kinematic 冒充 PX4 SITL 飞行，不隐瞒任何未验证项。

---

## 1. 全量验收矩阵

| 验收项目 | 状态 | 实测证据与说明 |
|---|---|---|
| **10 包独立干净检出构建** | **PASS** | `/tmp/skysentinel_phase2_clean_verify` 全新 `git clone --no-hardlinks` 执行 `./scripts/build.sh` 10/10 包全量通过，`ros2 pkg list` 全部发现 |
| **M0–M6 + Phase 2 自动化回归测试** | **PASS** | 14 个测试套 **130 / 130 PASS（0 失败）**：M0–M6 历史 124/124 零退化 + Phase 2 新增 6/6（`test_unified_motion.py` 5 项 + `test_mission_navigator.py` 1 项） |
| **统一运动后端接口（KINEMATIC / SITL）** | **PASS** | `sky_sentinel_msgs` 新增 `MotionStatus.msg`、`MotionCommand.srv`、`ExecutePath.srv`；`sitl_motion_node` 与 `kinematic_driver_node` 共用 `UnifiedPathTracker`，`skysentinel_full_system.launch.py` 互斥切换唯一运动控制源 |
| **PX4 SITL 实际接管与单目标飞行闭环** | **PASS** | `single_target_report.json`（338 帧状态追踪）：自主起飞至 `(4.017, 14.081, 1.464)` → 多航点平飞与 90° 偏航对准 `(5.169, 14.523, 1.499, 1.583)` → 过期路径版本拦截（`stale_path_revision: got 1 <= active 1`）→ 飞行中 `PAUSE/RESUME` → 返回起点 `(4.025, 13.990, 0.070)` 缓降移交 PX4 `AUTO_LAND` 自动上锁（`landed=true, armed=false`） |
| **FAST-LIO2 真实传感器定位闭环** | **PASS** | 8 分钟跨 A/B/C/D 四区真实 PX4 SITL 巡检遥测（`sitl_inspection_03_telemetry_summary.json`，Ground Truth 仅事后评分）：FAST-LIO2 vs GT（2,388 帧）**3D RMSE = 0.0480 m**（最大 0.0640 m）；PX4 vs GT（4,367 帧）**3D RMSE = 0.0679 m**；Actual vs Target（4,930 帧）**3D RMSE = 0.3134 m**（峰值 0.4397 m） |
| **Mode B 3D 分层规划与动态障碍撤销重规划** | **PASS** | `MissionNavigator` 复用 Underlay `LayeredGlobalPlanner` + `Volume` 扫掠球体净空 + `RouteArbitrator`；`test_mission_navigator.py` 实测动态障碍体素注入后触发净空失真检出、旧路径撤销及 `path_revision` 递增绕行重规划；M2 两张地图 8/8 规划回归零退化 |
| **真实 PX4 SITL 驱动的 5 目标自主工业巡检 + 返航上锁** | **PASS** | `logs/phase2_sitl_inspection_03` & `docs/validation/phase2/skysentinel_phase2_sitl_inspection_01_inspection_report.{json,md,html}`（总耗时 487.70 s，巡检 448.72 s，全程零碰撞零 ABORT）：**T3**（带 0.35 rad 偏航校正）`COMPLETED` (`gauge NORMAL`, `2.99 MPa`, conf `0.937`)、**T4** `ANOMALY_DETECTED` (`GAUGE_OVERPRESSURE`, `8.84 MPa`, conf `0.900`)、**T2** `ANOMALY_DETECTED` (`VALVE_LEAK`, conf `0.970`)、**T1** `COMPLETED` (`valve NORMAL`, conf `0.946`)、**T7_UNLISTED**（空白墙）经 1 次微调重试后标记 `PERCEPTION_FAILED` (`UNKNOWN`)；最终自主返航至 A 区缓降并自动上锁（`returned_home=true, msg="returned_landed_disarmed"`） |
| **真实 PX4 SITL 移动中故障保护证据** | **PASS** | 3 项移动中真实 SITL 注入全部通过并归档至 `docs/validation/phase2/`：<br>1) `moving_cancel`：移动中 `CANCEL_PATH` 立即撤销旧路径悬停刹车（制动漂移 0.341 m）后安全降落上锁；<br>2) `moving_ev_loss`：移动至 `(4.336, 14.100, 1.474)` 时 `SIGSTOP` `lio_px4_bridge`，立即检出 `px4_ev_fusion_inactive` 触发 `ABORT` + PX4 `AUTO_LAND`，14.43 s 安全着陆于 `(4.824, 13.881, 0.074)` 并自动上锁；<br>3) `duplicate_source`：飞行中注入第二个 `/fmu/in/trajectory_setpoint` 发布者，立即检出 `control_source_conflict` 并触发 `ABORT` 与 PX4 `COM_OBL_RC_ACT=4` 自主降落上锁 |
| **Mode A（FUEL）自主探索接入 PX4 SITL 联合长时飞行** | **PARTIAL / NOT RUN (LIVE SITL)** | `sitl_motion_node` 已实现受控 `ENABLE_EXTERNAL_TRAJ` / `DISABLE_EXTERNAL_TRAJ` 门控桥接 `/planning/pos_cmd`（含管廊包络裁剪、速度限幅与 1.5 s 超时悬停），M1 Mode A（12/12）与 M3（11/11）KINEMATIC 闭环回归全通过；但**本轮 5 目标真实 PX4 SITL 巡检采用经 SDF 净空验证的预建管廊通道，未在同一次 PX4 SITL 飞行中联跑全廊 Mode A 在线探索**，明确如实披露 |
| **连续不剪辑 RViz2 GUI 演示录像** | **NOT RUN** | 当前 `skysentinel-dev` 为无头容器（无 X11/桌面显示），RViz2 配置文件 `skysentinel_full_mission.rviz` 已静态验证并随包安装；完整 5 目标原图、标注图、遥测 JSONL 与 HTML/MD/JSON 报告均已归档保留 |

---

## 2. 失败实验与根因修复记录（如实保留，未删除）

1. **`logs/phase2_sitl_inspection_01`（FAIL — `tracking_err:0.87m`）**：首轮以 `0.65 m/s` 航速、`max_lead_distance_m=0.45 m` 飞向 T3 途中在 `(9.48, 14.18)` 处触发 `tracking_err:0.87m` 安全中止并由 PX4 接管 `AUTO_LAND`；同时暴露了 `InspectionMissionEngine` 在全部设备失败且返航失败时误报 `COMPLETED` 的缺陷（已修复为 `ABORTED`）。
2. **`logs/phase2_sitl_inspection_02`（FAIL — `attitude_tilt:0.45`）**：降速至 `0.50 m/s` 后仍在完全相同坐标 `(9.51, 14.02)` 触发倾角保护，经核查真实 `sky_sentinel_utility_tunnel_world.world` 确认主干管廊中心 `(10.00, 14.00, 2.25)` 存在实体承重柱 `m04_corridor_column`（此前 KINEMATIC 瞬移穿柱掩盖了该物理障碍）。随后通过 SDF 碰撞净空校核调整航路绕行南侧宽敞通道（全段净空 `>= +0.31 m` beyond 0.44 m 旋翼半径），第三轮 `phase2_sitl_inspection_03` 一次完整跑通！

---

## 3. 未解决问题与风险说明

1. **Mode A（FUEL）+ PX4 SITL 同轮在线探索与动态障碍实时重规划联飞**：接口与模块均已就绪（`ENABLE_EXTERNAL_TRAJ` + `MissionNavigator`），后续需安排专项长时 SITL 仿真实验验证 FUEL 探索轨迹在 PX4 物理动力学下的全廊覆盖率与动态障碍避让。
2. **高速与强扰动下 PX4 降落反弹及高度重置风险**：本轮采用缓降 `Z=0.25 m` 交接策略全部平稳落地自动上锁（5/5 真实 SITL 起降无高度重置），但仍限隔离仿真环境，`enable_real_control` 保持 `false`，不得直接外推至真实物理无人机。
3. **RViz2 GUI 连续录屏**：需在具备 X11 显示的桌面环境执行 `rviz2 -d $(ros2 pkg prefix sky_sentinel_mission)/share/sky_sentinel_mission/rviz/skysentinel_full_mission.rviz` 并同步启动 `scripts/phase2/run_sitl_inspection.py` 完成录制。

---

## 4. 干净检出复现说明

```bash
git clone --no-hardlinks /workspace/SkySentinel /tmp/skysentinel_verify
cd /tmp/skysentinel_verify
./scripts/build.sh
source ./scripts/env.sh
ros2 pkg list | grep '^sky_sentinel_'
```
