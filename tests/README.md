# SkySentinel 分层测试体系（L0–L4）

统一入口：[`scripts/run_tests.sh`](../scripts/run_tests.sh)

```bash
./scripts/run_tests.sh --tier L0       # 静态检查与一致性
./scripts/run_tests.sh --tier L1       # 纯逻辑 / 无 ROS 依赖单元测试
./scripts/run_tests.sh --tier all-ci   # L0 + L1（CI 默认目标）
./scripts/run_tests.sh --tier L2       # ROS 2 节点与接口集成测试（需容器 ROS 环境）
./scripts/run_tests.sh --tier L3       # Gazebo 仿真闭环（需显式 SKY_SENTINEL_RUN_L3=1）
./scripts/run_tests.sh --tier L4       # PX4 SITL / 实机（门禁阻断，需单独授权）
```

## 层级定义与覆盖清单

| 层级 | 目标 | 环境要求 | 覆盖文件 |
| --- | --- | --- | --- |
| **L0** | 语法、配置、架构边界与文档链接一致性 | `python3`、`pyyaml`（可选跳过 YAML）、`bash` | `compileall`（`drone_ws/src scripts tests apps/ground_station/tests`）、`scripts/check_engineering_consistency.py`、`bash -n scripts/*.sh scripts/**/*.sh` |
| **L1** | 纯逻辑 / ROS 无关单元测试 | `python3`、`pytest` 及纯 Python 依赖 | `tests/assets/test_model_assets.py`、`tests/gcs/test_archive_store.py`、`tests/gcs/test_runtime_profile.py`、`tests/m061r1/*.py`、`tests/m061r2/*.py`、`tests/m062/{test_health_monitor,test_motion_state_machine,test_px4_adapter,test_safety_and_trajectory}.py`、`tests/m1/test_mode_a_integration.py`、`tests/m4/test_perception_pipeline.py`、`tests/m5/test_inspection_mission.py`、`tests/phase2/test_architecture_boundaries.py`、`tests/test_m05*.py`、`apps/ground_station/tests/*.py`、`drone_ws/src/sky_sentinel_world/test/test_*.py`（27 个文件，无 ROS `all-ci` 实测全绿） |
| **L2** | ROS 2 节点、消息与服务集成测试 | `skysentinel-dev` 内 `source scripts/env.sh`（含 `rclpy`、`octomap_msgs`、`sensor_msgs_py`） | `tests/m062/test_observe_only_node.py`、`tests/m063/test_session.py`、`tests/m2/test_navigation.py`、`tests/m2r1/test_geometry.py`、`tests/m3/test_mission.py`、`tests/mapping/test_sensor_rays.py`、`tests/mapping/test_snapshot_service.py`、`tests/phase1/*.py`、`tests/phase2/test_mission_navigator.py`、`tests/phase2/test_unified_motion.py`（12 个文件） |
| **L3** | Gazebo 仿真与 KINEMATIC 闭环验证 | `gzserver` + `ros2` + `SKY_SENTINEL_RUN_L3=1` | 通过 `scripts/gcs2_kinematic_start.py` / `scripts/skysentinel_runtime.py` 执行隔离域受管验证（详见 `docs/validation/`） |
| **L4** | PX4 SITL、ARM、Offboard 与实机 | 独立授权 | 门禁阻断（`exit 4`），P0 阶段不运行 |

> 备注：`drone_ws/src/sky_sentinel_world/test/check_camera_fov.py` 为手工 FOV 辅助脚本，不作为自动 `pytest` 用例纳入 L1。

## 失败语义（Fail-Closed）

- 缺少 `pytest` 或 ROS 2 / Gazebo 依赖时，`scripts/run_tests.sh` 直接返回非零退出码（`3`），**不会静默跳过**。
- L3 门禁与 L4 授权门禁在未获显式开启时返回非零退出码（`4`）。

## 当前已知测试缺口

1. **C++ 单元测试缺失**：`drone_ws/src/*/CMakeLists.txt`（含 `sky_sentinel_gt_plugin`、`sky_sentinel_mapping`、`sky_sentinel_msgs`、`sky_sentinel_description`、`sky_sentinel_world`）目前均未配置 `BUILD_TESTING` / `ament_add_gtest` / `gtest`。
2. **L3 自动化脚本化待补齐**：目前 Gazebo 闭环验证通过 `scripts/gcs2_kinematic_start.py` 与 `scripts/skysentinel_runtime.py` 配合专项脚本执行，尚未封装为一键无头 L3 用例集。
3. **纯逻辑测试与 CI 对齐**：`L1` 按文件独立执行（避免 `tests/m061r1/test_geometry.py` 与 `tests/m2r1/test_geometry.py` 同名模块冲突），且覆盖范围较 `.github/workflows/consistency.yml` 更宽（含 `tests/gcs/*`、`tests/m1/*`、`tests/m2r1/*`、`tests/test_m05*.py`、`apps/ground_station/tests/*`、`drone_ws/src/sky_sentinel_world/test/test_*.py`）。
4. **`tests/m3/test_mission.py` 遗留导入路径问题**：经由 `scripts/m3/run.py` -> `scripts/m2final/trial.py:13` 导入 `recovery` 时在共享 L2 会话下报 `ModuleNotFoundError`。
