# SkySentinel 分层测试体系（L0–L4）

统一入口：[`scripts/run_tests.sh`](../scripts/run_tests.sh)

```bash
./scripts/run_tests.sh --tier L0       # 静态检查与一致性
./scripts/run_tests.sh --tier L1       # 纯逻辑 / 无 ROS 依赖单元测试
./scripts/run_tests.sh --tier all-ci   # L0 + L1（CI 默认目标）
./scripts/run_tests.sh --tier L2       # ROS 2 节点与接口集成测试（需容器 ROS 环境）
./scripts/run_tests.sh --tier L3       # Gazebo 仿真闭环（需显式 SKY_SENTINEL_RUN_L3=1）
./scripts/run_tests.sh --tier L4       # PX4 SITL 仿真验收（默认 exit 4 阻断，需显式 SKY_SENTINEL_RUN_L4=1；不含真机）
```

## 层级定义与覆盖清单

| 层级 | 目标 | 环境要求 | 覆盖文件 |
| --- | --- | --- | --- |
| **L0** | 语法、配置、架构边界与文档链接一致性 | `python3`、`pyyaml`（可选跳过 YAML）、`bash` | `compileall`（`drone_ws/src scripts tests apps/ground_station/tests`）、`scripts/check_engineering_consistency.py`、`bash -n scripts/*.sh scripts/**/*.sh` |
| **L1** | 纯逻辑 / ROS 无关单元测试 | `python3`、`pytest` 及纯 Python 依赖 | `tests/assets/test_model_assets.py`、`tests/gcs/*.py`、`tests/m061r1/*.py`、`tests/m061r2/*.py`、`tests/m062/{test_health_monitor,test_motion_state_machine,test_px4_adapter,test_safety_and_trajectory,test_sitl_ev_grace,test_sitl_uorb_target_grace,test_sitl_control_tick_abort_skip}.py`、`tests/m1/{test_mode_a_integration,test_native_explorer}.py`、`tests/m4/test_perception_pipeline.py`、`tests/m5/test_inspection_mission.py`、`tests/p1/*.py`、`tests/p2/test_fault_and_concurrency.py`、`tests/phase1/{test_snapshot_core,test_volume_slices}.py`、`tests/phase2/test_architecture_boundaries.py`、`tests/test_m05*.py`、`apps/ground_station/tests/*.py`、`drone_ws/src/sky_sentinel_world/test/test_*.py`（41 个文件 / `230 passed` + `test_gcs_core` `10/10 passed`） |
| **L2** | ROS 2 节点、消息与服务集成测试 | `skysentinel-dev` 内 `source scripts/env.sh`（含 `rclpy`、`octomap_msgs`、`sensor_msgs_py`） | `tests/m062/test_observe_only_node.py`、`tests/m063/test_session.py`、`tests/m2/test_navigation.py`、`tests/m2r1/test_geometry.py`、`tests/m3/test_mission.py`、`tests/mapping/test_sensor_rays.py`、`tests/mapping/test_snapshot_service.py`、`tests/phase1/{test_mapping_package,test_mission_and_exploration,test_mission_quick_accept,test_navigation_package}.py`、`tests/phase2/{test_mission_navigator,test_unified_motion}.py`（13 个文件，实测 `43 passed`） |
| **L3** | Gazebo 仿真与健康门禁验证 | `gzserver` + `ros2` + `SKY_SENTINEL_RUN_L3=1` | `scripts/run_tests.sh --tier L3` 启动隔离 Resident Gateway 并校验 `/api/health`（默认 profile：`zone_c_inspection`） |
| **L4** | PX4 SITL 仿真端到端验收与 ULog 审计（不含真机） | `gzserver` + `ros2` + `pyulog` + `numpy` + `SKY_SENTINEL_RUN_L4=1` | 默认未设标志位时仍返回 `exit 4`（`BLOCKED`）；显式 `SKY_SENTINEL_RUN_L4=1` 调用 `scripts/l4_sitl_acceptance.py run` 完成安全锁检查、健康门禁、Zone C `PT1–PT5` 闭环、运行态单一控制源检查与自动 ULog 审计 |

> 备注：`drone_ws/src/sky_sentinel_world/test/check_camera_fov.py` 为手工 FOV 辅助脚本，不作为自动 `pytest` 用例纳入 L1。

## 失败语义（Fail-Closed）

- 缺少 `pytest` 或 ROS 2 / Gazebo 依赖时，`scripts/run_tests.sh` 直接返回非零退出码（`3`），**不会静默跳过**。
- L3 门禁与 L4 授权门禁在未获显式开启时返回非零退出码（`4`）。

## 可选可靠性 / 长稳 Runner（非默认 CI）

[`scripts/run_reliability_soak.py`](../scripts/run_reliability_soak.py) 为显式启用的 KINEMATIC 长稳采样工具（不纳入默认 CI），直接复用 `scripts/skysentinel_runtime.py` 并在每轮采集 `/api/health` 与 `/proc/<pid>` 的 RSS/线程/FD 指标，退出时屏蔽 `SIGINT`/`SIGTERM` 确保清理并输出 JSON 摘要；支持隔离覆盖参数 `--ros-domain-id`、`--gcs-port`、`--gazebo-master-uri`、`--archive-dir`、`--evidence-dir`：

```bash
python3 scripts/run_reliability_soak.py \
  --profile zone_c_inspection \
  --duration-s 300 \
  --interval-s 10 \
  --ros-domain-id 231 \
  --gcs-port 8791 \
  --gazebo-master-uri http://127.0.0.1:11631 \
  --archive-dir /tmp/skysentinel_soak/archive \
  --evidence-dir /tmp/skysentinel_soak/evidence \
  --runtime-dir /tmp/skysentinel_soak \
  --output-json /tmp/skysentinel_soak/summary.json
```

新增 L1 回归测试已纳入 `scripts/run_tests.sh`：`tests/gcs/test_perception_correlation.py`、`tests/p2/test_fault_and_concurrency.py`（当前 L1 共 33 文件 / 189 用例）。

## 当前已知测试缺口

1. **C++ 单元测试**：`sky_sentinel_mapping` 已建立 `ament_cmake_gtest` 基线（`test/test_read_tree.cpp`，6 tests passed）。
2. **L3 profile 端口固定**：`scripts/run_tests.sh --tier L3` 直接复用 `scripts/skysentinel_runtime.py`；当容器中已有历史进程占用 `8769`/`8770` 时，`preflight` 按 fail-closed 阻断（不杀外部进程）。如需隔离端口与域 ID 回归，可使用 `scripts/run_reliability_soak.py` 的隔离覆盖参数或直接调用 `scripts/gcs2_kinematic_start.py`。
3. **纯逻辑测试与 CI 对齐**：`L1` 按文件独立执行（避免 `tests/m061r1/test_geometry.py` 与 `tests/m2r1/test_geometry.py` 同名模块冲突），与 `.github/workflows/consistency.yml` 对齐（33 文件 / 189 用例）。
