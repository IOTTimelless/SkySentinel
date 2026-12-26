## L4 PX4 SITL 仿真验收、交接自动下降与证据归档（2026-12-26）

- **Zone A 交接自动降回认证高度层（`1281a86`）**：`route_planner_node.py` 在 `READY` 前增加 `SETTLING_ALTITUDE` 阶段（`20s` 超时兜底），`native_explorer_node.py` 自动经 `/sky_sentinel/motion/execute_path` 降回认证切片高度层（实测 `2.43 m → 2.21 m → READY`），前端免手动下降直接规划成功；同步修复 Web GCS `staticMapReady` / `customMode` 对 Zone C `PT1–PT5` 的按钮门控。
- **PX4 ULog 懒加载与运行目录发现（`d29af16`）**：`gateway/flightlog/{store,archive,service}.py` 与 `gateway.py` 默认扫描 `logs/runtime/*/px4_stack/px4/log/*/*.ulg`，`/api/flight-logs` 改用 `stat` + 魔数头快速列表与 `COALESCE` 元数据保留，前端 `flight_log_analysis.js` 按需懒加载单文件详情（LRU 缓存上限 `2`）。
- **L4 PX4 SITL 验收闭环（`956c9c5`，仿真验证，非真机验收）**：新增 `scripts/l4_sitl_acceptance.py` 并将 `--tier L4` 保持默认 `BLOCKED (exit 4)`、显式 `SKY_SENTINEL_RUN_L4=1` 放行。实测 Zone C `PT1–PT5`（`gcs2_193ef7fa641349ce83631d66acc1ca96`，总耗时 `220.42s`，巡检 `143.64s`）达成 `COMPLETED`、`5/5` 零重试、`returned_home=true`、`final_arming_state=1`；运行态 `ROS_DOMAIN_ID=204` 确认 `/planning/pos_cmd` 无发布者且 `/fmu/in/*` 仅由 `sky_sentinel_sitl_motion_node` 唯一发布；Zone A（`03_26_06.ulg`）与 Zone C（`05_01_54.ulg`）ULog 自动化审计均 `pass: true`（`neg_dt=0`、`zero_dt=0`、`vision_data_stopped=0`、`dead_reckoning=0.0s`、零空中 reset）。
- **仓库审计、冗余清理与证据入库**：
  - 删除已废弃的重复样式文件 `apps/ground_station/frontend/flight_log.css` 并移除 `gateway.py` 中对应旧静态路由（现统一由 `/css/flight_log.css` 提供）。
  - 将此前遗漏的 3 个通过测试（`tests/gcs/test_gateway_context_and_diagnostics.py`、`tests/m1/test_native_explorer.py`、`apps/ground_station/tests/test_gateway_refactor.py`）纳入 `scripts/run_tests.sh` `L1_TESTS`；`./scripts/run_tests.sh --tier all-ci` 最新实测 **L0 `PASS` + L1 `41` 文件 / `230 passed` + `test_gcs_core` `10/10 passed`**。
  - 将精选轻量验收证据（`docs/validation/evidence/l4_20261226/`，`44K`）与 7 张浏览器/观测实测截图（`docs/validation/images/l4_20261226/`，`1.3M`）连同 `SHA256SUMS` 归档入库，同步更新 `README.md`、`docs/architecture/overview.md`、`docs/interfaces/ros2_interfaces.md`、`docs/validation/evidence_index.md`、`docs/validation/L4_sitl_acceptance_report.md`、`docs/roadmap/current_status.md` 与 `tests/README.md`。
- **Agent 协作基线（`2815799`）**：新增 `CLAUDE.md` 与 `.agents/`（`skysentinel-delivery-workflow` skill 及 `verified_delivery.py`）。

## QGC Desktop GCS Localization, Domestic AMap & Unified Bringup (2026-12-25)

- **Full Simplified Chinese UI (`apps/qgc_gcs/custom/`)**: Localized all 5 HUD zones, toolstrip actions, mission/exploration/archive drawers, HTML inspection reports, and safety gate feedback into Simplified Chinese; added `SkySentinelChineseTranslator` (`QTranslator`) to cover QGC v5.0.8 native toolbar/menu strings without modifying `upstream/`.
- **Domestic Online Map (AMap China)**: Configured `CustomURL` default to AMap Chinese vector street map, added one-click switching among Local ENU 2D grid, AMap Street (`style=8`), AMap Satellite (`style=6`), and AMap Road (`style=7`) with automatic tile-cache reset and China viewport locking.
- **Bridge QoS & Unified `./start.sh` / `./stop.sh`**: Fixed `/sky_sentinel/navigation/map_slice` subscriber durability mismatch (`VOLATILE`) in `qgc_ros2_bridge`; upgraded root `./start.sh` and `./stop.sh` to transparently launch and cleanly stop Web GCS, PX4 SITL simulation, QGC ROS 2 bridge, video bridge, Gazebo 3D (`gzclient`), RViz2, and host `SkySentinelGCS`.
- **Illustrated User Guide**: Added [`docs/guides/SkySentinel_GCS_User_Guide.md`](docs/guides/SkySentinel_GCS_User_Guide.md) with live screenshots covering desktop QGC, domestic AMap, Web GCS, and RViz2.

## QGC Desktop Ground Control Station (`apps/qgc_gcs/`, 2026-12-25)

- **Standalone QGC v5.0.8 Desktop GCS**: Added `apps/qgc_gcs/` completely decoupled from `apps/ground_station/` (Web GCS), adapting to existing SkySentinel ROS 2 interfaces (`sky_sentinel_msgs`) via a cross-container loopback IPC (`skysentinel.qgc.ipc.v1`, TCP `127.0.0.1:19450` NDJSON) and RTP H.264 video bridge (`udp://127.0.0.1:5600`).
- **IPC & Bridge (`apps/qgc_gcs/proto/`, `apps/qgc_gcs/bridge/`)**: Implemented `protocol.hpp`, `qgc_ros2_bridge` (subscribing `/sky_sentinel/motion/status`, `/sky_sentinel/perception/result`, `/sky_sentinel/exploration/status`, `/sky_sentinel/mission/status`, `/sky_sentinel/navigation/status`, and calling `MotionCommand.srv` / `ExecutePath.srv` / `InspectDevice.srv` with `HOVER` enum and `HOLD -> INVALID_COMMAND` rejection), and `ros2_gst_video_bridge` (FFmpeg `libx264` + RTP H.264). Verified `11/11` bridge unit tests (`ctest`).
- **QGC Custom Plugin & 5-Zone HUD (`apps/qgc_gcs/custom/`, `apps/qgc_gcs/tests/`)**: Implemented `SkySentinelCorePlugin`, `SkySentinelBridgeClient`, `SkySentinelVehicle`, `SafetyGatedCommandController`, `LocalEnuMapItem`, `InspectionMissionModel`, `ExplorationHandoverModel`, `PerceptionArchiveStore`, and 7 QML HUD/FlyView layers. Verified `SkySentinelGCS` Release build (318/318 targets), `5/5` QtTest suites (`offscreen`), and zero QML load errors.

## Runtime visualization (2026-12-23)

- The resident GCS startup now enables the Gazebo client and RViz2 for each KINEMATIC scene by default. Both viewers use the scene's isolated runtime environment and are owned by its supervisor. Added a shared live visualization configuration and a `--headless` option for non-interactive runs.

## P4 Release Preparation (v1.0.0 Candidate, 2026-12-23)

- **README professionalization**: Rewrote `README.md` to clearly distinguish self-developed Overlay modules from reused Underlay/third-party algorithms (FAST-LIO2, FUEL, PX4, OctoMap), added the Web Ground Station & SQLite `ArchiveStore` to the system architecture diagram, selected verified demo evidence (including GCS-4 Web Ground Station screenshot and reports), streamlined the 7-step KINEMATIC quickstart, and accurately disclosed L0–L4 test status and open limitations.
- **License & third-party compliance audit**: Confirmed no root `LICENSE` exists yet (`6` `Apache-2.0`, `3` `BSD-3-Clause`, `sky_sentinel_world` `TODO`); left legal license selection to the repository owner without altering existing copyright notices. Confirmed `UAV Simulation.tar.xz` (`1.8G`, SHA-256 recorded in `dependencies/versions.yaml`) must not be published as a Release Asset until redistribution rights are confirmed.
- **Video migration & release readiness**: Re-verified all 8 MP4 evidence files (`90.25 MiB`, exact sizes & SHA-256) against `docs/validation/evidence_index.md`. Because `gh` CLI is unavailable and external push/Release authorization is pending, all MP4s remain intact in Git and release status is `RELEASE PENDING` (proposed tag: `v1.0.0`).

## P3-Final Document Consolidation & Asset Governance (2026-12-23)

- **Restored unique SSE probe**: Restored `scripts/gcs3_sse_probe.py` after verifying `scripts/run_reliability_soak.py` samples `/api/health` rather than `/events` SSE cadence directly.
- **Consolidated 14 superseded/process Markdown docs** (zero `archive/` dump; unique root causes, failure records, and frozen thresholds merged into canonical final reports):
  - GCS-3 series (`GCS-3_acceptance_report.md`, `GCS-3_R2_root_cause_analysis.md`, `GCS-3_R2_final_validation.md`, `GCS-3_R3_event_stream_analysis.md`) → `docs/validation/GCS-3_R3_final_validation.md`.
  - M0.6.1-R1 micro-reports (`M0.6.1-R1_{dry_run,fix,geometry,localization,px4_safety}_report.md`) → `docs/validation/M0.6.1-R2_localization_root_cause.md`.
  - Frozen protocol stubs (`M2_Final_protocol.md`, `M3_protocol.md`) → `M2_Final_acceptance_report.md` / `M3_acceptance_report.md`.
  - Superseded governance snapshots (`docs/development/documentation_audit.md`, `docs/development/repository_cleanup_report.md`, `docs/validation/V1.0_documentation_governance_report.md`).
- **SHA-256 evidence index & P4 release plan**: Expanded `docs/validation/evidence_index.md` with exact size, SHA-256, and reproduction method for all 8 MP4 + 2 PDF assets (`93.92 MiB` retained in Git; no `gh` CLI or Release authorization yet).

## P3 Repository Governance & Documentation Slimming (2026-12-23)

- **Removed legacy Mission skeleton & duplicate configs**: Deleted `mission_orchestrator_node.py`, `launch/mission.launch.py`, `config/mission_default.yaml`, its `setup.py` entry, unreferenced `config/m061r1/px4_safety.json`, and duplicate `config/m061r2/px4_safety_policy.json` (SSOT: `drone_ws/src/sky_sentinel_motion/config/px4_safety_policy.json`); updated `tests/p1/test_runtime_config.py` to validate the SSOT directly.
- **Removed unreferenced scripts, duplicate binaries & prompt handouts**: Deleted `scripts/gcs3_sse_probe.py`, `scripts/m2r1/live.rviz`, `docs/validation/m2final/demo1/rviz.mp4` (`9.17 MiB`), duplicate JSONs (`baseline_geometry.json`, `live_geometry.json`), 9 duplicate `docs/validation/m3/r{8..15,17}/scene.world.gz` copies, `docs/gcs/next_stage_prompt.md`, and `docs/gcs/root_agents_addendum.md`.
- **Hardened `.gitignore` & synced docs**: Added `.pytest_cache/`, `.coverage`, `*.sqlite3*`, `*.db`, and `*.partial` to `.gitignore`; updated `docs/roadmap/current_status.md`, `tests/README.md`, `docs/gcs/README.md`, `docs/architecture/runtime_dataflow.md`, and `docs/architecture/SkySentinel_System_Architecture.md`.
- **Clarified P2-Final acceptance boundary**: Explicitly distinguished 3/3 auto-inspections (`PASS`), 10-minute mixed-lifecycle stability (`PASS`), continuous 10-minute full-stack online (not fully verified because Gateway restart triggered fail-closed supervisor teardown), and 60-minute soak (`OUT_OF_SCOPE`).

## P2-Final Acceptance & Contract Closure (2026-12-23)

- **End-to-end `mission_id` contract**: Appended optional `string mission_id` to `InspectDevice.srv` request and `PerceptionResult.msg`; wired through Mission → Perception → Gateway → SQLite ArchiveStore; removed active-`mission_state` fallback in `gateway.py` (unknown IDs archive with `mission_id=None` + `perception_unknown_mission_id` audit event). Added `tests/gcs/test_perception_correlation.py`.
- **C++ & runtime hardening**: Added `lifecycle_mutex_` + `shutting_down_` teardown guard in `ground_truth_plugin.cpp` (disconnecting outside mutex first); added validated non-mutating `apply_profile_overrides()` + 5 CLI override flags to `scripts/skysentinel_runtime.py` and `scripts/run_reliability_soak.py`; added `tests/p2/test_fault_and_concurrency.py`.
- **Full build & test verification**: Rebuilt 8/8 packages (`8.66s`), `INTERFACE_CHECK_OK: True True`, C++ gtest `6/6`, L0 `PASS`, L1 `33/33` files (`189 passed`), L2 `43 passed in 15.13s`.
- **10-minute isolated KINEMATIC acceptance (`605.1s`, `ROS_DOMAIN_ID=231`, `GCS_PORT=8791`)**:
  - 3/3 `COMPLETED` auto-inspections: `gcs2_59963c95f1d04c5dae51570d0830e556` (`26.65s`), `gcs2_046e2cb5fdfb4f7fb310234710a74198` (`26.75s`), `gcs2_3f8b036699214b68bf64dcbe1609a001` (`26.71s`).
  - SQLite: `4` missions (`3 COMPLETED`, `1 ABORTED`), `6` inspections (`null_mission_inspections=[]`), `6` detections, `10` media (`sha256_match=true`), `/api/archive/integrity` `issues=[]`.
  - Cancel: `gcs2_c28688aa78f649e2a6dc35aabe1df56a` → `ABORTED` in `1.05s`.
  - Gateway restart: `ids_match=true`, truthful fail-closed `ok=false` after supervisor tore down child stack; clean stop (`NO_OWNED_ORPHANS`). Note: this was a **mixed-lifecycle** 10-minute run, not continuous 10-minute full-stack uptime.
  - **60-minute continuous soak**: marked `OUT_OF_SCOPE`.

## P2 Reliability, Concurrency & Observability Hardening (2026-12-23)

- **Live baseline & fault injection (isolated `zone_c` KINEMATIC)**: Startup ready in `10.63s`, idle `/api/health` avg `14.03ms` (P95 `25.66ms`), mission `START` `HTTP 202` in `49.6ms`, `SIGINT` shutdown `13.09s` (`exit_rc=0`, zero orphans), and 3× repeat-cycle leak check (`gazebo` `+0.0 MB`, `overlay` `+0.2 MB`, `gateway` `+0.3 MB`, `tmp_files` `0→0`). Found & fixed missing `--map` pre-spawn timeout bug in `scripts/gcs2_kinematic_start.py`.
- **Reliability & concurrency fixes**:
  - `inspection_mission_node.py`: added `self._stop_event`, `stop_worker(timeout=5.0)` invoked from both `destroy_node()` and `main()` `finally:`, and lock-guarded `scheduler`/`state` reads.
  - `archive_store.py` / `gateway.py`: enabled `PRAGMA busy_timeout=5000`, restricted `finish_mission()` to `ended_utc IS NULL`, added `inspection_mission_id()`, and prevented inactive/stale perception results from attaching to a newer mission (optional `string mission_id` `.msg` contract change deferred awaiting user approval).
  - C++ RAII & bounds: `ground_truth_plugin.cpp` resets `update_connection_` before publishers/`node_` in `~GroundTruthPlugin()`; `read_tree.cpp` adds `std::isfinite` bounds check (`exit 5`) and early output-stream check (`exit 6`).
  - Observability & soak runner: `health.py` adds backwards-compatible `reason` field on offline entries; `skysentinel_runtime.py stop()` reports `escalation`; added opt-in `scripts/run_reliability_soak.py` (documented in `tests/README.md`).
- **Verification**: Independent diff review 0 defects; incremental build `3/3` (`sky_sentinel_mapping`, `sky_sentinel_mission`, `sky_sentinel_gt_plugin`, `30.0s`); C++ gtest `6/6`; L0 `PASS`; L1 clean non-ROS `31/31` files (`179 passed`); L2 `43 passed in 15.00s`; ASan/UBSan on `read_tree.cpp` `0 findings`.
- **Status note**: **60-minute continuous soak & 3× full auto-inspection loop remain `PARTIAL`** (reusable `scripts/run_reliability_soak.py` ready; short 3× repeat-cycle leak check passed).

## P1-Final Architecture Hardening (2026-12-23)

- **Snapshot `core/` decoupling**: Replaced ROS duck-typing in `sky_sentinel_mapping/core/snapshot.py` with pure `BinaryOctreeSnapshot` + `save_snapshot_bytes()`; moved `octomap_msgs/Octomap` conversion and default provenance to `ros_interface/octomap_adapter.py`. Retained `motion -> mapping` as a clean acyclic pure-core DAG.
- **Mission quick-accept & timeout cleanup**: `inspection_mission_node.py` (canonical runtime node; `mission_orchestrator_node.py` scoped as legacy M3 skeleton) now handles `'START'` via quick-accept with a tracked background worker thread, duplicate-`START` rejection, shutdown cancel+join in `destroy_node()`, and `remove_pending_request()` on RPC timeouts.
- **Config SSOT & drift guards**: Redirected `scripts/m062_start.py`, `tests/m061r2/test_px4_preflight.py`, and `tests/m062/test_safety_and_trajectory.py` to `drone_ws/src/sky_sentinel_motion/config/px4_safety_policy.json` (historical `config/m061r2/` & `config/m061r1/` retained for P3); added read-only drift-guard tests in `tests/p1/test_runtime_config.py` without altering `mode_a_tunnel.yaml` provenance.
- **Gateway hardening**: Updated `archive_store.py` (`_recover_open_missions()` includes `'REQUESTED'`; new guarded `promote_mission_running()`), `gateway.py` (`'RESULT_UNKNOWN'` on RPC exception; `integrity_cache.invalidate()` after `add_media()`), and `media_service.py` (unique per-session temp filename in `MediaRecorder.start()`).
- **Docs**: Updated `docs/architecture/SkySentinel_System_Architecture.md` with P1-Final hardening and remaining tech debt (`PerceptionResult.msg` `mission_id`, in-process `MissionNavigator`, `.srv` vs `.action`, duplicated `camera_init <-> world` helpers, P3 config/legacy archival).

## P1 Architecture Refactoring (2026-12-23)

- **Mapping `core/` decoupling**: Replaced `Volume.layers()` with pure-NumPy `Volume.slice_arrays()` in `sky_sentinel_mapping/core/volume.py`, moved `OccupancyGrid` conversion to `ros_interface/occupancy_grid_adapter.py`, removed lazy `ament_index_python` import, and updated `scripts/check_engineering_consistency.py` `CORE_FORBIDDEN_IMPORTS` to forbid `nav_msgs`, `ament_index_python`, `tf2_ros`, `octomap_msgs`, `sky_sentinel_msgs`, `cv_bridge`, and `builtin_interfaces`. Guarded `route_planner_node.py` against `release_request is None`. Added pure L1 test `tests/phase1/test_volume_slices.py`.
- **Motion contract & `core/` purity**: Exported `GOAL_STATUS_SUCCEEDED = 'SUCCEEDED'` from `sky_sentinel_motion/core/path_tracker.py` and updated `kinematic/driver_node.py` and `px4_sitl/sitl_motion_node.py` (fixing the `'REACHED'` mismatch); removed lazy `ament_index_python` import from `sky_sentinel_motion/core/models.py`.
- **Gateway split (REST/SSE compatible)**: Extracted `apps/ground_station/gateway/health.py` (with `IntegrityScanCache` TTL `30.0s` + invalidation) and `media_service.py` (shared frame decode/JPEG encode, locked `MediaRecorder`, deduplicated inspection archival); consolidated `_call_service()`, fixed mission lifecycle `REQUESTED` → `RUNNING` on acceptance, and preferred explicit `m.mission_id` in `perception_result()` (`gateway.py`: `882` → `832` lines). Added `tests/gcs/test_gateway_modules.py`.
- **Runtime profile & Underlay root governance**: Added `resolve_underlay_root()` and strict `read_profile()` validation (`ros_domain_id` `0..232`, `gcs_port` `1..65535`, `spawn_world` 3 finite numbers) in `scripts/skysentinel_runtime.py`; parameterized hardcoded `/workspace/mid360-uav-sim` in 7 scripts (`m0_5_start.py`, `m1_mode_a_start.py`, `run_skysentinel_mission.py`, `m4/evaluate_gazebo_perception.py`, `m2r1/live.py`, `m3/run.py`, `m2final/trial.py`). Added `tests/p1/test_runtime_config.py`.
- **Docs**: Updated `docs/architecture/SkySentinel_System_Architecture.md` with P1 changes, synced stale GCS-4 boundary wording to `PASS`, and recorded remaining technical debt (Services vs Actions, duplicate planning/mission nodes, `motion/core` → `mapping/core` import, duplicate `px4_safety_policy.json`, `snapshot.py` `Octomap` duck-typing, `config/m061r1/px4_safety.json` deferred to P3).

## P0-Final Quality Baseline Closure (2026-12-23)

- Aligned `.github/workflows/consistency.yml` with `./scripts/run_tests.sh --tier L0` and `--tier L1` (27 files / 151 tests, 12 subtests in clean non-ROS venv); remote GitHub Actions remains `PENDING` until pushed.
- Fixed L2 `ModuleNotFoundError: No module named 'recovery'` in `scripts/m2final/trial.py` (now imports `sky_sentinel_navigation.core.bounded_recovery.recover`); full L2 suite passes (`36 passed in 9.56s`).
- Wired `scripts/run_tests.sh --tier L3` to `scripts/skysentinel_runtime.py` and verified an isolated headless `zone_c` KINEMATIC regression (`healthy=true`, 10 online sources, clean `SIGINT` exit `0`, zero orphans).
- Added the first C++ `ament_cmake_gtest` baseline in `sky_sentinel_mapping` (`test/test_read_tree.cpp`, `colcon test-result`: 6 tests, 0 failures).
- Recorded `UAV Simulation.tar.xz` size (`1913224292` bytes), SHA-256 (`bfdbd0d76783765d74547fce2f2224192250421bfa5345836f764b5314daa29a`), `UAV_ENV_RECORD/` pinned commits, and patch forward/re-apply/reverse idempotency checks in `dependencies/`.
- Parameterized hardcoded `mid360.csv` path in `scripts/m0_5_start.py` via `SKY_SENTINEL_MID360_SCAN_MODE_CSV`; deferred `core/volume.py` lazy `nav_msgs` adapter decoupling to P1.

## P0 Engineering Quality Baseline & Reproducibility (2026-12-23)

- **CI 与纯 Python L1 测试修复**：将 `sky_sentinel_mapping/core/volume.py` 顶层 `nav_msgs.msg.OccupancyGrid` 导入下移至 `Volume.layers()`，解除 `core/` 的 ROS 2 导入泄漏；将 `tests/m061r1/test_alignment.py` 从已删除的 `analyze_static.interp` 迁移至现存 `sky_sentinel_mapping.core.time_align.align_by_sim_timestamp`；将 `.github/workflows/consistency.yml` 中 `actions/checkout` 升至 `@v5`、`actions/setup-python` 升至 `@v6`。隔离无 ROS 干净 Python 3.10 venv 实测 `static` exit `0`、`pure-python-tests` `15/15` 通过（77 passed）。远端 GitHub Actions 状态在推送前仍为 **`PENDING`**。
- **L0–L4 分层测试入口**：新增 [`scripts/run_tests.sh`](scripts/run_tests.sh)（`--tier L0|L1|L2|L3|L4|all-ci`）与唯一测试层级说明 [`tests/README.md`](tests/README.md)。
- **Underlay / Overlay 依赖与补丁治理**：更新 `dependencies/versions.yaml` 与 `dependencies/README.md`，固化容器/ROS/Gazebo/PX4/Python 实测版本及 Underlay 归档来源说明，并将 3 个已授权 Mode A 退出补丁归档至 `dependencies/patches/`（`patch --dry-run -p1` 全通）。
- **干净 worktree 隔离构建验证**：基于 `HEAD` `22754c1` 创建临时分离 worktree 并在 `skysentinel-dev` 中使用独立 `--build-base`/`--install-base`/`--log-base` 对只读 Underlay 执行全新构建，10/10 Overlay 包完成（`1min 40s`，`COLCON_EXIT=0`），并核验宿主机缺失 Underlay/Overlay 时的 `preflight` fail-closed 报错；临时 worktree 已清理。

## GCS-4 Mode A shutdown fix & acceptance PASS (2026-12-23)

- **Underlay 最小化 3 文件修复（用户显式授权）**：原文件备份至 `logs/underlay_backup_20261223/`；在 `traj_server.cpp` 与 `waypoint_generator.cpp` 的 `ros::spin()` 后显式重置全局 `ros::Publisher`（及 `percep_utils_`）以消除静态析构顺序崩溃，在 `fuel_input_bridge.py` 的 `finally:` 中屏蔽 `SIGINT`/`SIGTERM` 并以 `if rclpy.ok():` 保护 `rclpy.shutdown()`。使用与 `skysentinel-dev` 同镜像的临时 `--rm` 容器增量重建 `plan_manage`、`waypoint_generator`、`my_mission`。
- **Overlay 退出链路修复**：`exploration_supervisor.py` 在 `finally:` 清理阶段屏蔽 `SIGINT`/`SIGTERM` 并保护 `rclpy.shutdown()`；`m1_mode_a_start.py` 的 `stop_all()` 改为优先发送 `SIGINT` 并等待 `12.0s` 后再按 `SIGTERM`（`6.0s`）/`SIGKILL`（`2.0s`）升级。
- **验收结果**：隔离 Mode A 验证（ROS Domain `231`）中全部 5 个节点均以退出码 `0` 正常退出、零报错、零孤儿进程，`pytest` 回归 `18 passed in 0.23s`。证据见 `docs/validation/evidence/gcs4/underlay_shutdown_fixed_20261223.json`。GCS-4（KINEMATIC 边界）更新为 **`PASS`**；PX4 SITL、ARM、Offboard 与真机飞行仍为 `OUT_OF_SCOPE`。

## GCS-4 Underlay shutdown diagnostic probes (2026-12-23)

- `6161347`：在隔离 Mode A 运行中验证 `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` 无法消除 Underlay 退出故障（`traj_server` `-6`，`waypoint_generator` `-9`）。证据见 `docs/validation/evidence/gcs4/underlay_fastdds_udp_probe_20261223.json`。
- `29447f5`：验证顺序逐个向 Underlay 子进程发送退出信号仍复现相同故障，排除单纯信号扇出顺序作为充分修复手段。证据见 `docs/validation/evidence/gcs4/underlay_sequential_shutdown_probe_20261223.json`。

## GCS-4 owned-child lifecycle monitor (2026-12-23)

- `gcs2_kinematic_start.py` 现在监视其拥有的子进程。Mode A launch 子进程结束后，启动器会执行剩余 Owned stack 的清理并退出，不再留下 Gazebo/Motion 残留父进程。
- 隔离 ROS Domain `227` 回归验证通过。Underlay 的 `waypoint_generator` / `traj_server` 清理异常仍未解决，继续保留为 `PARTIAL`。
- 证据见 `docs/validation/evidence/gcs4/lifecycle_monitor_regression_20261223.json`。

## GCS-4 current Underlay lifecycle evidence (2026-12-23)

- 复现并保存当前拥有 Mode A KINEMATIC 运行的退出证据。`fuel_input_bridge` 与 `exploration_supervisor` 退出 `-2`，`waypoint_generator` 退出 `-6`，`traj_server` 退出 `-11`，`exploration_node` 正常退出。
- 更新 GCS-4 验收报告、覆盖矩阵、架构文档、README 和部署指南，明确连续浏览器演示与真实 `EROFS` 写入失败已经有证据，当前唯一未关闭的核心项是 Underlay 退出生命周期异常。
- 证据见 `docs/validation/evidence/gcs4/underlay_shutdown_owned_run_20261223.json`。

## GCS-4 KINEMATIC 集成复验增量（2026-12-22）

- 修复 Zone C 正式地图缺少 `tunnel.json` sidecar 导致 `route_planner` 和 MissionNavigator 启动失败的问题，并让统一 profile preflight 检查地图元数据。
- 通过真实浏览器连续提交三轮 T2→T1 自动巡检，三轮均完成、返航，T1/T2 均返回 `DETECTED/NORMAL`。
- 通过真实 `ExplorationCommand START` 触发 Zone A 探索，覆盖率达到 `0.9222`，但地图交接在 `PROBING` 超时，GCS-4 继续保持 `BLOCKED`。

## GCS-4 统一运行入口基线（2026-12-22）

- 新增 `config/runtime/zone_a_exploration.json` 和 `config/runtime/zone_c_inspection.json`，显式绑定场景、地图、Mission 配置、ROS Domain、Gazebo URI 和 Gateway 端口。
- 新增 `scripts/skysentinel.sh` / `skysentinel_runtime.py`，提供 profile preflight、实例清单、Gateway/数据源 readiness、status 和只停止自身进程组的生命周期管理。
- 记录当前完整系统启动边界。原 `scripts/bringup.sh` 仍是业务组合 Launch，不代表 Gazebo、Mapping、Navigation、Gateway 的完整编排。

## GCS-2 场景 B 与起降补充（2026-12-22）

- 完成正式设备 T2、T1 的 KINEMATIC 多设备导航、实际到达和自主返航验证，感知识别结果保持 `NOT_RUN`。
- 完成 A 区 `--vertical-pad` 浏览器 TAKEOFF/HOVER/LAND 闭环，状态序列为 `LANDED → TAKING_OFF → READY_HOVER → LANDING → LANDED`，PX4 SITL 仍未运行。
- 为垂直 Gazebo service 回执增加异常捕获，服务失败时进入 `ABORTED`，不让异常退出 Motion 节点。

# 更新记录

## GCS-3-R3 浏览器事件流与自动巡检验证（2026-12-22）

- 新增持久化本地浏览器代理和 SSE 探针，10 分钟实测收到 2271 个事件，最大间隔 0.587 s。
- 完成真实浏览器断开/恢复验证，页面正确切换 `OFFLINE/N/A` 并重新同步 `KINEMATIC` 状态、位姿、点云和 RGB。
- 完成浏览器创建的 T2→T1 KINEMATIC 自动巡检，Mission `gcs2_93a9f99a1d074e178fbda2d8429b3b27` 完成并返航。
- 记录首次录像目录清理导致的失败，并在恢复持久归档目录后生成真实 MP4 和 SHA-256 清单；完整录像专项与真实异常识别仍未关闭，GCS-3 继续标记为 BLOCKED。
- 通过真实浏览器完成录像开始/停止状态闭环，120 秒 SSE 采样收到 467 个事件，最新 MP4 归档时长约 140.19 秒。
- Gateway Mission 级 Perception 回调现在同时归档 `image_path` 和 `annotated_image_path`，前端任务详情增加 HTML/JSON 报告生成入口。
- 真实浏览器任务验证 T2 异常 `VALVE_LEAK`、T1 正常结果及人工复核持久化。修复后的新一轮任务出现 `endpoint outside safe volume`，失败证据保留，GCS-3 仍为 BLOCKED。
- 结合 R2 三轮自动巡检通过基线和 R3 新增浏览器、录像、异常识别、复核及动态采样证据，GCS-3 在 KINEMATIC 范围内关闭为 `PASS`。本轮失败运行继续保留在验收证据中。

## GCS-3-R1 真实运行复验（2026-12-22）

- 在隔离 Gazebo KINEMATIC 实例中验证真实 RGB、拍照、连续帧录像、T1/T2 识别请求、raw/annotated 媒体归档、人工复核、HTML/JSON 报告和 Gateway 重启恢复。
- 修复首次拍照的 SQLite 外键顺序、事件记录列数、任务档案生命周期和重复 Perception 反馈幂等；`NOT_DETECTED` 不再返回识别成功。
- 前端巡检档案增加按设备拍照识别、历史任务详情、媒体预览和人工复核入口。
- 真实多目标运动被地图扫掠球体净空拒绝；GCS-3-R1 标记 BLOCKED，详见 `docs/validation/GCS-3_acceptance_report.md` 和 `docs/validation/GCS-3_R2_final_validation.md`。

## GCS-3 载荷与档案基础（2026-12-22）

- 新增 `apps/ground_station/gateway/archive_store.py`：SQLite 任务/巡检/媒体/检测/复核/事件记录，SHA-256 内容寻址、幂等归档、完整性扫描和 HTML/JSON 报告。
- Gateway 增加真实 RGB 拍照、连续帧 MP4 录像、已有 Perception 服务调用、档案查询及人工复核接口；接口只读真实相机，不绕过 Motion 控制权。
- 新增 `docs/validation/docs/gcs/project_design.md`，明确 T1/T2 模型、感知链路、时间域和尚未实测的实时验收边界。

- GCS-2 接入实测 Mode A 探索、Mid-360 地图交接及认证航线执行。Navigation 只在 Motion 独占悬停并验证地图净空后开放规划。

- 在 Mapping launch 增加可选 Mid-360 射线建图，保留原传感器时间和坐标系，生成真实三态 OctoMap 快照。
- 修复 Mapping 快照服务等待 OctoMap 响应时阻塞接收回调的问题。新增 ROS 服务回归，校验生成快照及版本摘要。

## GCS-2 KINEMATIC 闭环增量（2026-12-21）

- 新增隔离的 GCS-2 KINEMATIC 启动入口，真实检查到 Gazebo、相机、点云、Odometry 和 MotionStatus 在线，且 planning/pos_cmd publisher count 为 0。
- 正式前端增加地图选点和航点 X/Y/Z/yaw 编辑，Gateway 增加 Mode A/Mission 状态只读订阅和任务控制适配。
- 真实 HTTP HOVER 与两点路径执行通过，重复路径版本和 OBSERVE_ONLY 控制被拒绝。
- 场景 A/B/C、浏览器截图、录像、设备任务和 Mode A 地图交接仍待完成，不将本增量标记为最终验收。

## Phase 3 架构审计、统一 Ports 修复与精简权威文档体系（2026-12-17）

- **依赖倒置与三后端状态统一**：将 `MotionBackendProtocol`、`MotionBackendMode`、`MotionFeedback`、`MotionCommandResult` 迁入 `sky_sentinel_motion/core/ports.py`（`backends/base.py` 保留兼容重导出）；在 `ros_interface/conversions.py` 新增 `feedback_to_motion_status_msg()`，消除重复消息组装；让 `KINEMATIC`、`OBSERVE_ONLY`、`SITL_CONTROL` 三个后端统一实现 `backend_mode` 与 `get_feedback()`，并补齐 `OBSERVE_ONLY`（`motion_node`）的 `/sky_sentinel/motion/status` 只读发布器（仍保持零 `/fmu/in/*` 发布器）。
- **精简高质量架构文档体系**：移除 `docs/architecture/` 下 9 份过时/冗余阶段架构文档（完整保留 `docs/validation/` 下所有历史验收与实验证据），建立 7 份源码级权威架构文档（`overview.md`、`package_architecture.md`、`runtime_dataflow.md`、`motion_lifecycle.md`、`navigation_lifecycle.md`、`mission_lifecycle.md`、`architecture_decisions.md`），含三张完整 Mermaid 架构图与实际 ROS 2 节点/Topic/Service 对照表，并同步更新 `docs/README.md`。
- **真实运行时与全量回归验证**：在 `skysentinel-dev` 完成 10 包构建、33 组（157 项）自动化测试及隔离 `ROS_DOMAIN_ID` 下的 `OBSERVE_ONLY`、`KINEMATIC`（`TAKEOFF` + `ExecutePath` + 过期版本号拒绝）、`SITL_CONTROL`（fail-closed 门禁）与 `Mission + Perception + Motion` 多节点 ROS 2 服务网实测。

## 全项目内部架构分层重构与工程规范化（2026-12-17）

- **重点重构 `sky_sentinel_motion`**：将 18 个平铺模块按职责重构为 `core/`（零 ROS 2/平台依赖的核心模型、13 状态机、5 阶段 `AbortPhase`、`SafetyGuard`、`HealthMonitor`、`TrajectoryManager`、`UnifiedPathTracker`、`dds_time`）、`backends/`（新增统一契约 `base.py`，清晰划分 `kinematic/`、`observe_only/`、`px4_sitl/` 三个后端；将 `SITLRuntimeHandle` 从 1142 行节点拆回 `px4_sitl/instance.py`）、`monitoring/` 与 `ros_interface/`；通过 `IsolatedSITLRuntime` 抽象基类实现依赖倒置，解除 `core/` 对 `px4_sitl` 的反向依赖且不降低安全门禁。
- **分层重构其余 5 个核心业务包**：`sky_sentinel_mapping`（`core/` + `ros_interface/`，拆出 `MapSnapshotNode`）、`sky_sentinel_navigation`（`core/` + `adapters/` + `application/` + `ros_interface/`）、`sky_sentinel_exploration`（`core/` + `ros_interface/`）、`sky_sentinel_perception`（`core/` + `application/` + `ros_interface/`）、`sky_sentinel_mission`（`core/` + `application/` + `ros_interface/`）。
- **补齐全部 10 个 ROS 2 Package 的独立 `README.md`**，同步更新 `docs/architecture/overview.md`。
- **升级架构门禁与 CI**：在 `scripts/check_engineering_consistency.py` 新增 `core/` 零 ROS 2/平台依赖检查、Perception 零 Ground Truth 依赖检查与 10 包 README/链接检查；新增 `tests/phase2/test_architecture_boundaries.py` 并纳入 `.github/workflows/consistency.yml`。

## 仓库首页、工程规则与文档入口完善（2026-12-17）

- 全面更新 `README.md`，补齐 ROS 2 分层架构图、10 个正式 Package 职责表、核心技术栈、M0–M6 与 Phase 2 真实阶段验收矩阵（严格区分 Kinematic / PX4 SITL / NOT RUN / 物理硬件边界）、真实场景与异常样例截图/报告入口、快速构建启动与已知限制。
- 完善 `AGENTS.md`，显式列出 10 个正式 Package 的职责与依赖方向，防止重复建包并明确 Underlay 复用与安全门禁。
- 扩展 `docs/README.md` 为统一的权威文档与 M0–M6 / Phase 2 验收报告入口，并在 8 份历史阶段架构/审计文档顶部标注归档标识指向唯一总体架构入口 `docs/architecture/overview.md`。

## 工程深度治理与稳定性加固（2026-12-17）

- 修复 `sky_sentinel_mission` 中 `PAUSE` 导致任务提前退出并返航的逻辑缺陷及 `START` 并发重入风险，新增 `PAUSE/RESUME` 自动化回归测试。
- 修复 `sky_sentinel_motion` 中 `GazeboKinematicDriver` 禁用外部轨迹后悬停态仍放行 `/planning/pos_cmd` 的逻辑缺陷、`UnifiedSITLMotionNode` Abort 移交异常掩盖与退出清理问题，并消除正式包内硬编码容器绝对路径。
- 修复 `sky_sentinel_navigation/launch/navigation.launch.py` 默认启动未注册 Underlay 可执行文件问题，为 `PlanningWorkerNode` 增加畸形请求容错与 `LayeredPlannerAdapter.close()` 资源释放；补齐 8 个包的 `package.xml` 运行依赖，对齐 `motion_default.yaml` 与 `iris_mid360.urdf.xacro`。
- 强化 `scripts/check_engineering_consistency.py` 与 `.github/workflows/consistency.yml`（增加 YAML/JSON 配置语法、`enable_real_control=false` 门禁、Markdown 相对链接及 14 个纯 Python 单元测试套）；补齐 `docs/interfaces/ros2_interfaces.md`、`docs/guides/quickstart.md` 并同步架构与状态文档。
- 完成 10 包干净隔离构建（13.0 s）、32 文件 152/152 全量回归测试及 `scripts/bringup.sh` 三模式（`kinematic` / `observe_only` / `sitl_control`）运行时与零残留回收验证。

## Phase 2 PX4 SITL 全链路自主巡检集成

- 在 `sky_sentinel_msgs` 新增统一运动执行类型化接口：`MotionStatus.msg`、`MotionCommand.srv`、`ExecutePath.srv`。
- 在 `sky_sentinel_motion` 新增共享版本化路径跟踪器 `UnifiedPathTracker` 与统一 PX4 SITL 运动节点 `sitl_motion_node`（`unified_sitl_motion_node.py`），并升级 `kinematic_driver_node` 暴露完全一致的 `/sky_sentinel/motion/*` 接口，打通 KINEMATIC 与 PX4 SITL 上层统一契约；新增 `tests/phase2/test_unified_motion.py`。
- 完成 4 项真实 PX4 SITL 1.14.3 + FAST-LIO2 物理飞行与移动中故障保护实测并归档至 `docs/validation/phase2/`：`single_target`（起飞、多航点偏航、过期路径拒绝、PAUSE/RESUME、返航缓降自动上锁）、`moving_cancel`（移动中撤销路径并安全降落）、`moving_ev_loss`（移动中 EV 断流触发 ABORT 与 PX4 自主降落上锁）、`duplicate_source`（飞行中重复控制源检出并触发安全退出上锁），4/4 PASS。
- 在 `sky_sentinel_navigation` 新增 `MissionNavigator`（复用 Underlay `LayeredGlobalPlanner` + `Volume` 扫掠球体净空校核 + `RouteArbitrator` 动态障碍旧路径撤销与重规划，新增 `tests/phase2/test_mission_navigator.py`）；升级 `sky_sentinel_mission/inspection_mission_node.py` 与 `skysentinel_full_system.launch.py` 支持统一 `kinematic | observe_only | sitl_control` 后端切换，新增 `config/sitl_inspection_mission.yaml` 与 `scripts/phase2/run_sitl_inspection.py`。
- 完成真实 PX4 SITL 1.14.3 + FAST-LIO2 + M4 真实相机感知驱动的 5 目标连续自主工业巡检与自主返航缓降自动上锁闭环（`logs/phase2_sitl_inspection_03`，耗时 487.70 s，`returned_home=true, returned_landed_disarmed`，T3/T4/T2/T1 全部准确识别、T7 空墙有限重试后标记 `PERCEPTION_FAILED`；FAST-LIO2 vs GT 3D RMSE = 0.0480 m），完成 10 包独立干净检出构建与 14 组 130/130 自动化回归测试，发布 `docs/architecture/Phase2_sitl_integration_architecture.md` 与 `docs/validation/Phase2_sitl_acceptance_report.md`。

## M6 完整系统集成与最终验收

- 完成 10 个 SkySentinel 正式 ROS 2 Package 的独立干净检出全量构建验证（13.0 s，`ros2 pkg list` 全部发现）及 M0–M6 全量 13 组自动化回归测试（124/124 PASS）。
- 发布最终系统架构文档 `docs/architecture/M6_system_architecture.md` 与最终验收报告 `docs/validation/M6_final_acceptance_report.md`（严格区分 PASS / BLOCKED / NOT RUN / STATIC VERIFIED）。

## M5 自主工业巡检业务闭环

- 在 `sky_sentinel_mission` 中实现完整多设备巡检系统：`InspectionScheduler`（优先级+最近邻排序、去重、暂停/取消、检查点断点恢复）、`ObservationPlanner`（朝向/FOV/距离校验与有限微调）、`DeviceInspectionExecutor`（17 态单设备反馈驱动生命周期）、`InspectionMissionEngine`（多目标编排+自主返航）、`InspectionReportGenerator`（JSON/Markdown/HTML 结构化报告）与 `InspectionMissionNode`（`MultiThreadedExecutor` + `/Odometry` 反馈 + `/planning/pos_cmd` + `/sky_sentinel/mission/trigger` + RViz Marker）。
- 新增统一系统启动 Launch `skysentinel_full_system.launch.py`、科幻工业风格 RViz2 配置 `skysentinel_full_mission.rviz` 与一键系统运行入口 `scripts/run_skysentinel_mission.py`。
- 通过 `tests/m5/test_inspection_mission.py`（覆盖全部 8 类异常/恢复）与真实 Gazebo 7 目标连续自主巡检及返航演示（62.80 s，T1–T6 全部准确识别、T7 空墙如实标记 `PERCEPTION_FAILED`、自主返航成功），归档报告至 `docs/validation/m5/` 并输出 `docs/architecture/M5_inspection_mission_architecture.md` 与 `docs/validation/M5_acceptance_report.md`。

## M4 工业设备视觉感知与异常识别

- 新增类型化 ROS 2 接口包 `sky_sentinel_msgs`（`ImageQuality.msg`、`DeviceDetection.msg`、`PerceptionResult.msg`、`InspectDevice.srv` 及 M5/M6 任务消息），避免使用 JSON 字符串 Topic 作为正式通信协议。
- 新增正式视觉感知包 `sky_sentinel_perception`：包含 `CameraAdapter`（接入 `/drone/camera/image_raw` 与 `/drone/camera/camera_info`、可选复用 Underlay `/camera/capture`）、`ImageQualityAssessor`、`EquipmentDetector`、`EquipmentStateRecognizer`、`AnomalyDiagnoser`、`PerceptionResultManager` 与 `SkySentinelPerceptionNode`，零 Ground Truth 推理依赖。
- 完成真实 Gazebo Classic 11 两轮 66 个多视角在线样本 + 24 个退化质量样本的冻结量化评测（`docs/validation/m4/m4_eval_metrics.json`）：设备检测 Macro F1 = 1.0000、异常识别 Macro F1 = 1.0000、UNKNOWN 准确率 = 1.0000、质量门禁拒识率 = 1.0000、均值延迟 26.09 ms / P95 34.87 ms；新增 `docs/architecture/M4_perception_architecture.md` 与 `docs/validation/M4_acceptance_report.md`。

## 模型资产管理与机器人描述规范化（Stage A）

- 新增架构审计与设计文档 `docs/architecture/SkySentinel_model_asset_architecture.md`，完整评估 URDF/Xacro/SDF/Mesh/World 现状、Underlay BSD-3-Clause 复用路径与分阶段零回归迁移方案。
- 新增正式 ROS 2 描述包 `sky_sentinel_description`，提供 `iris_mid360.urdf` / `iris_mid360.urdf.xacro`、`config/sensor_extrinsics.yaml`（唯一外参真相源）、`launch/robot_description.launch.py` 与 `THIRD_PARTY_LICENSES.md`。
- 在 `sky_sentinel_world` 建立独立工业模型库 `models/`（6 个独立可加载 Gazebo 模型：`industrial_valve_{normal,leak}`、`pressure_gauge_{normal,high}`、`electrical_cabinet_{normal,alarm}`）与独立材质文件 `materials/scripts/sky_sentinel_industrial.material`，通过 `env-hooks` 与 `scripts/env.sh` 注册 `GAZEBO_MODEL_PATH` / `GAZEBO_RESOURCE_PATH`，并保持原 `.world` 与全部几何回归零变化。

## Phase 1 核心业务代码归位与架构规范化

- 新增正式 ROS 2 软件包 `sky_sentinel_mapping`（`ament_cmake` + `ament_cmake_python`），集成 C++ `read_tree` 编译、一次性静态 `world_anchor_node`、版本化 OctoMap 快照服务 `map_snapshot_node`、三态体素图/3D EDT/六层高度投影 `Volume` 以及公共 `transforms`、`time_align`、`geometry`、`world_math` 库，原 `scripts/` 中对应业务模块改为薄兼容层。
- 将 `sky_sentinel_motion_test` 正式演进重构为 `sky_sentinel_motion`，彻底移除 `common.py` 中的 `sys.path.insert` 与对 `scripts/` 的反向依赖；迁入 `dds_time`、`lio_px4_bridge_node`、`px4_preflight`、`sitl_instance`、`sitl_executor`（收回 `scripts/m063_run.py` 长期 SITL 执行循环）及运动学仿真后端 `kinematic_driver_node`；`motion.launch.py` 正式加载 `config/motion_default.yaml`。
- 新增正式 ROS 2 软件包 `sky_sentinel_navigation`，归位 3D 分层全局规划适配（复用 Underlay `LayeredGlobalPlanner`）、局部 APF 试算适配（复用 `LocalCostVolumeAPF`）、有界水平狗腿恢复、无先验前向走廊动态障碍监测、版本化路径仲裁器 `RouteArbitrator` 与常驻规划节点 `planning_worker_node`，`tunnel.bt` 与 `aligned.bt` 均通过 8/8 规划回归。
- 净化 `sky_sentinel_exploration`（移出运动学假定位驱动至 `sky_sentinel_motion`，`mode_a_exploration.launch.py` 正式加载 `config/mode_a_tunnel.yaml` 并显式区分 `lidar_to_imu_z_offset_m=0.14` 与 `lidar_to_base_z_offset_m=0.16`，补齐 `package.xml` 依赖）；新增正式 ROS 2 软件包 `sky_sentinel_mission`，实现显式任务生命周期状态机 `MissionLifecycle`（`IDLE→EXPLORING→MAP_HANDOVER→NAVIGATING→COMPLETED/ABORTED`）、态势可视化与组合式编排节点 `mission_orchestrator_node`。
- 完成独立干净检出 7 包全量构建、119/119 项单元测试（含 54/54 历史验收基线零回归）、M2 两张地图 8/8 规划回归及 M3 限定 A 区运动学端到端复验，输出 `docs/architecture/phase1_refactor_report.md` 并更新 `docs/architecture/SkySentinel_software_architecture_audit.md`。

## M3 自主探索与导航闭环

- 复用 Mode A 探索、同轮 Mid-360 三态地图和 Mode B 规划，增加单控制源任务交接、三目标导航、路径版本与动态障碍接管。
- 最终代码完成干净构建与 54 项单元测试；限定 A 区三轮 Gazebo 运动学任务均完成三目标及两次路径接管，保存失败实验和连续演示。广区域、故障覆盖、真实定位及 PX4 飞行尚未验收，详见 [M3 验收报告](docs/validation/M3_acceptance_report.md)。

## 初始化

- 添加 SkySentinel 项目级开发与安全规范。

## M-1a 环境接入方案

- 保存独立项目与原工程环境复用方案。

## 开发环境

- 配置独立容器的 overlay 工作空间构建入口。

## M-1a 运行验收

- 配置统一 ROS 发现环境，并验证既有 Mode A 探索及 Mode B 单目标拍照降落链路。

## M0.1 基础管廊场景

- 添加 40 m × 28 m 管廊世界、基础墙体与起降区，并验证区域连通性。

## M0.2 科幻工业视觉

- 在保留 M0.1 碰撞边界的前提下增加模块墙板、灯带、区域标识、起降标记及可隐藏的视觉顶棚。

## M0.3 工业巡检设备

- 增加两组阀门、两只压力表和两台电气柜，提供正常及异常外观和可配置状态。
- 添加设备观察点几何检查及近景记录；使用独立几何生成器管理场景资源。

## M0.3 设备验收与状态完善

- 分离设备描述和场景真值，通过重启场景按设备配置切换状态，不改写源世界文件。
- 修正电气柜悬空和开门后状态灯不可见的问题，更新六个相机观察点并记录状态与视野测试。

## M0.4 — 三维导航障碍与探索布局

- 为 G 区增加可绕行的分支隔断，添加分层管道、结构柱、梁、桥架和静态维修障碍；保留 M0.3 设备和真值。
- 记录障碍坐标、静态净空、Gazebo 加载与短时 RTF 对比，并标明原探索范围和六层地图的限制；未运行算法或飞行验收。

## M0.4.1 三维场景审计

- 记录三维障碍的碰撞与视觉几何、无人机包络、关键净空、G 区连通拓扑和 Mid-360 静态可观测性；几何图及采样检查不代表实际飞行和雷达验收。

## M0.5 基础仿真接入入口（待运行验收）

- 增加复用旧环境的受控启动入口、A 区 spawn 配置和进程隔离检查；当前已有 Gazebo 进程，完整 PX4 / 传感器 / FAST-LIO 联调尚未执行。

## M0.5 静态链路运行验证

- 完成两轮受控启动和停止，记录传感器、FAST-LIO、PX4 通信与实时因子；修正 TCP TIME_WAIT 导致的重启前置检查误报。完整 TF、视觉融合和飞行仍未验收。

## M0.5 定位链路修复（验收进行中）

- 为复用的定位桥提供仿真时间与 DDS 时钟适配，并根据现有模型和 FAST-LIO 配置校验雷达、IMU 静态坐标关系；完整 TF 和图形问题仍需验收。

## M0.5 静态链路验收修复

- 修正仿真时钟下 PX4 视觉里程计时间戳，并验证实际融合状态。
- 补充基于模型外参与仿真初始对齐的 TF，完善静态启动检查与验收记录。

## M0.6 静态系统联调（运动待批准）

- 记录两轮静态启停、传感器和 PX4 融合采样，并制定 A 区受控运动草案及安全前置条件。

## M0.6.1 首次运动准备审查

- 审查静止对齐、A 区假设扫掠净空、PX4 失效保护及离线控制设计；关键实测未满足，首次运动仍阻塞。

## M0.6.1-R1 静态采集与离线修复

- 增加静态定位数据采集与分析、SDF 碰撞扫掠和 Mock 状态机；记录未完成的 PX4 安全接管和定位根因。

## M0.6.1-R2 Ground Truth 时间同步、Z 轴偏差根因修复与 PX4 预检

- 新增 SkySentinel Gazebo Classic `WorldPlugin`（`sky_sentinel_gt_plugin`），以 50 Hz 仿真时间直接发布 `/sky_sentinel/gt/{model_pose,imu_pose,lidar_pose}`，替代 `gz model -p` 轮询；升级 `m05_world_anchor.py` 为基于仿真时间的一次性静态锚定。
- 定位并证实 Z 轴负向偏差根因（`filter_size_surf/map=0.5 m` 与 4.5 m 室内净高整数倍相位叠加引发 ikd-Tree 单向体素棘轮），新增自有 `config/m061r2/fast_lio_mid360.yaml`（`0.2 m`）；同条件 120.0 s 仿真时间 A/B 验证 Z 轴均值误差由 `-0.08784 m` 降至 `-0.00564 m`（-93.6%）。
- 新增坐标系变换与参考点守卫、严格仿真时间戳对齐分析工具、PX4 二进制四重核实与只读 fail-closed 安全预检模块（保持 `enable_real_control: false`），并补充 18 项自动化测试与 5 份验收报告。

## M0.6.2 受控运动系统正式开发

- 新增独立 ROS 2 软件包 `sky_sentinel_motion_test`，实现统一 `PX4ControlAdapter`（`MOCK` / `OBSERVE_ONLY` / 门控 `SITL_CONTROL`，保持 `enable_real_control: false`）、13 状态反馈驱动非阻塞运动状态机（含 5 阶段 `AbortPhase` 飞控接管生命周期）及受控轨迹管理器（显式世界→PX4 本地原点标定、边界/连续性/运动学与 SDF 扫掠检查）。
- 实现双时钟（仿真时间 + 单调墙钟）真实数据健康监测（LiDAR、IMU、FAST-LIO、TF、PX4、`/clock`、控制源唯一性）与 Fail-closed 安全守卫（复用 `px4_preflight`、禁止实时 Ground Truth 入控）。
- 实现实时 JSONL 遥测记录与 4 类分离误差评估、RViz2 4 色轨迹/边界/状态可视化与独立启动入口 `scripts/m062_start.{py,sh}`；新增 27 项自动化测试（全量 80/80 通过），并完成静止 SITL `OBSERVE_ONLY` 零控制发布器真实集成验证，输出 `docs/validation/M0.6.2_acceptance_report.md`。

## M0.6.3 受控运动与失效保护验证

- 接入独立 PX4 SITL 实例核验、uORB 命令反馈、外部定位与目标时效监测，保持真实设备控制关闭。
- 完成 A 区最终三轮受控往返及自动上锁，增加缓降交接、Gazebo 接触记录、轨迹评分与 RViz2 演示。
- 记录失联、定位中断与跳变、暂停和重复接管的实际结果。保留越界和高度重置失败轮次，速度与移动中故障风险仍待验证。见 [M0.6.3 验收报告](docs/validation/M0.6.3_acceptance_report.md)。

## M1 Mode A 复用适配与 Mode B 继承盘点

- 完成原工程 `/data/workspace/mid360-uav-sim` 中 Mode A（FUEL / Frontier / LKH TSP / Kinodynamic A* / B-spline / `traj_server`）与 Mode B（OctoMap / 六层高度地图 / 3D A* / APF / Global Replan / `/camera/capture` 拍照服务）只读源码审计与 A/B/C/D 复用分类，零修改原工程。
- 新增 SkySentinel Overlay 包 `sky_sentinel_exploration` 与启动入口 `scripts/m1_mode_a_start.{py,sh}`：通过 Underlay 直接复用原有 Mode A 核心算法并适配 40m×28m×4.5m 工业管廊参数（自动生成独立 LKH `single.par` 修复原硬编码路径段错误），补齐探索历史记录、A–H 区域覆盖率与探索效率评价、确定性终止策略以及 `enable_real_control: false` / 零 PX4 控制发布者与 Mode A/B 互斥审计。
- 完成 12 项 M1 单元测试（M0.6.2 27 项无回归）、真实 Gazebo 工业管廊多区域闭环探索实验（75s 生成 94 条 B-spline 轨迹、航程 55.77 m、覆盖 441.5 m² / 54.24%、效率 5.58 m²/s、零 PX4 控制）及真实 M0.5 静止 SITL + FAST-LIO2 在线接入验证。见 [M1 审计与复用方案](docs/validation/M1_mode_a_b_audit_and_reuse.md) 与 [M1 验收报告](docs/validation/M1_acceptance_report.md)。

## Engineering consolidation (2026-12-17)

- 收敛正式 Mission 的运动职责：移除 `/planning/pos_cmd` 业务直控和本地插值后备链路，统一使用 `ExecutePath`、`MotionCommand` 和 `MotionStatus`。
- 新增 `scripts/bringup.sh` 作为 KINEMATIC、OBSERVE_ONLY、SITL_CONTROL 的统一入口；环境和构建脚本支持 `SKY_SENTINEL_UNDERLAY_ROOT`。
- 建立 `docs/architecture/overview.md`、文档索引、当前状态、依赖复现边界和工程治理验收报告。

## Unreleased

- Add GCS-1 local Web ground station with an `OBSERVE_ONLY` ROS 2 Gateway, versioned state contract, three workspace views, freshness/offline handling, and read-only acceptance evidence.
- Add formal Mode A `ExplorationCommand` service and expose the real inspection target manifest through the Gateway. The planner workspace now has exploration controls, while mission START is queued asynchronously so the browser remains responsive.
- Add GCS-2 typed Navigation `PlanRoute` service and connect the planner page to Navigation clearance certification before Motion `ExecutePath`. Verified in one continuous KINEMATIC run: route accepted at revision 1 and reached `READY_HOVER` with `goal_status=SUCCEEDED`; unsafe map endpoints are rejected with `endpoint outside safe volume`.

- GCS-2: corrected industrial mission terminal semantics and connected browser-selected target IDs to scoped authoritative mission manifests; all-target perception failure is reported as FAILED.
- GCS-2 browser KINEMATIC integration now displays the ROS camera, world-frame LiDAR and a versioned occupancy slice, certifies waypoint and return paths with Navigation, and clears stale telemetry on disconnect. Published the A-zone acceptance evidence and the outstanding device coverage and exploration handover limits.
## GCS-3-R2 空间几何与真实巡检复验（2026-12-22）

- 确认 R1 使用 M3 A 区快照导致 Zone C T1/T2 端点越界，改用 GCS-2 已验证的 config/maps/zone_c/tunnel.bt 和 Zone C manifest。
- 新增 gcs2_kinematic_start.py --mission-config，使 Mission、Gateway 和任务清单使用同一配置，未关闭安全包络或绕过 Navigation。
- 完成三轮 T2→T1 KINEMATIC 自动巡检，T1/T2 实际识别、媒体归档、SQLite 任务关联和 Gateway 重启恢复通过。
- 记录 120 秒 RGB 静止采样和真实浏览器截图。回环链路的 /events 长连接、RGB 运动/录像专项采样及异常复核仍为 BLOCKED/NOT RUN，详见 docs/validation/GCS-3_R2_final_validation.md。

## GCS-4 module health diagnostics (2026-12-23)

- Gateway `/api/health` now exposes source-backed module status and explicit unavailable measurements, with regression coverage. Commit `d7071d5`.
- Runtime readiness now uses the profile's required ROS services. Mission profiles no longer require the unlaunched Mode A service, while service inventory remains visible in health diagnostics.
## GCS 3.0 flight log rebuild (2026-12-24)

- Removed the previous flight-log implementation and rebuilt the source tree around native PX4 ULog discovery, immutable file downloads, SQLite indexing, task correlation, and a new read-only analysis workspace.
- Native SITL re-run remains pending because the existing simulation instance is protected by the startup preflight guard.
