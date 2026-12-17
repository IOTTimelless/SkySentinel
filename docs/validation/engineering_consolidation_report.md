# Engineering Consolidation 验收报告

日期：2026-12-17
仓库：`/data/workspace/SkySentinel`
基线：`main`，改造前 HEAD `735f72f`

本轮治理提交：`c7afc94`；验收修复提交：`722bfc9`。

## 基线

当前 checkout 包含 10 个 ROS 2 package、约 98 个源码/配置文件、409 个 Markdown 文件（包含历史报告）以及 Phase 2、M0–M6 日志和测试材料。工作区在改造前无未提交修改。仓库历史最近提交记录了 10 包干净构建和 130/130 自动化回归，但该结果属于历史证据。

## 本次收敛

- Mission 删除直接发布 `/planning/pos_cmd` 的业务路径和本地插值后备链路；统一通过 `ExecutePath`、`MotionCommand` 与 `MotionStatus` 与 Motion 交互。
- 新增 `scripts/bringup.sh`，统一 `kinematic|observe_only|sitl_control` 运行入口；历史阶段脚本保留为证据复现工具。
- `scripts/env.sh`、`scripts/build.sh` 支持 `SKY_SENTINEL_UNDERLAY_ROOT`，缺少 Underlay 时 fail-closed。
- 日志默认路径改为 checkout 相对路径，减少容器绝对路径耦合。
- 新增当前架构唯一入口、文档索引、状态/技术债务和依赖复现边界说明。

## 验证（2026-12-17 容器复验）

- GitHub Actions `repository-consistency#1` 失败原因已确认：Python 3.10 的 `compileall` 不接受 workflow 中的 `--exclude` 长选项；已改为兼容命令。
- `skysentinel-dev` 中使用独立 `build-governance/install-governance/log-governance` 完成 10/10 包全量干净构建，约 12.4 s。`sky_sentinel_gt_plugin` 只有 Gazebo CMake 开发警告。
- 32 个测试文件、151 个测试用例全部通过。由于历史日志目录和测试目录存在同名模块，测试按文件隔离运行，避免 `ImportMismatchError` 污染实际结果。
- `scripts/bringup.sh` 的 `kinematic`、`observe_only`、`sitl_control` 均实际启动到对应 Motion 节点；Mission、Perception 服务和 `/sky_sentinel/motion/*` 接口就绪。发现并修复了 `set -u` 破坏 ROS `setup.bash` 环境加载的问题。
- M4 Gazebo 在线感知复验通过：66 样本，检测 Macro F1 `1.0000`，异常 Macro F1 `1.0000`，UNKNOWN 准确率 `1.0000`，退化质量拒识率 `1.0000`，均值延迟 `24.25 ms`，P95 `34.01 ms`。
- M5/M6 Gazebo 多目标巡检复验通过：任务 `COMPLETED`，耗时 `71.85 s`，7 个目标中 6 个完成/异常识别，T7 按预期标记 `PERCEPTION_FAILED`，`returned_home=true`。
- 文档相对链接检查：82 个 Markdown 文件，缺失链接 0。
- 正式包反向依赖 `scripts` 检查通过；仅历史 world 测试脚本保留 `sys.path` 兼容导入，不属于业务代码。

## 深度架构整改与复验（2026-12-17 二轮）

基于 `4e24c13` 对全部 10 个 ROS 2 Package、配置、依赖、Launch 与 CI 进行了源码级深度审查与直接整改：

- **Mission 生命周期与防重入修复**：修复 `InspectionMissionEngine.run()` 在 `PAUSE` 期间将 `next_target() is None` 误判为任务结束并提前返航的缺陷，新增 `test_engine_pause_waits_and_resumes_without_early_return_home` 回归测试；在 `InspectionMissionNode._handle_trigger('START')` 增加防重入互斥保护（`mission_already_running`）。
- **Motion 后端安全与退出清理修复**：修复 `GazeboKinematicDriver._pos_cmd_cb` 在禁用外部轨迹时仍因 `and` 条件误放行 `/planning/pos_cmd` 的缺陷（改为 `or`）；修复 `UnifiedSITLMotionNode._step_abort()` 在 `request_land()` 异常时误推进状态掩盖移交失败的问题；完善 `UnifiedSITLMotionNode` 与 `GazeboKinematicDriver`、`ModeAExplorationSupervisor`、`LayeredPlannerAdapter` 的定时器取消与节点/执行器销毁路径。
- **配置、依赖与路径解耦**：消除 `sky_sentinel_motion`（`sitl_instance.py`、`px4_preflight.py`、`motion_node.py`）硬编码 `/workspace/...` 路径，统一经 `REPO_ROOT` / `SKY_SENTINEL_UNDERLAY_ROOT` 解析；对齐 `motion_default.yaml` 中 `sky_sentinel_kinematic_driver` 参数名；在 `iris_mid360.urdf.xacro` 补齐与 `iris_mid360.urdf` / `sensor_extrinsics.yaml` 一致的 `gps0_link`；修复 `navigation.launch.py` 默认启动当前 Underlay 未注册节点 `my_mission/global_replan_manager` 的问题并为 `PlanningWorkerNode.solve` 增加畸形 JSON 容错；补齐 8 个包的 `package.xml` 运行依赖（`gazebo_dev`、`builtin_interfaces`、`sky_sentinel_description`、`launch`、`launch_ros`、`ament_index_python`）。
- **CI 强化与包顶层解耦**：对 `sky_sentinel_mapping/__init__.py` 与 `sky_sentinel_mission/__init__.py` 的 ROS 消息导出加可选导入保护，解锁无 ROS 2 环境下的纯 Python 测试；`scripts/check_engineering_consistency.py` 扩展校验全部 YAML/JSON 语法、`enable_real_control=false` 安全门禁及 Markdown 相对链接；`.github/workflows/consistency.yml` 覆盖全量 `scripts/**/*.sh` 语法与 14 个纯 Python 单元测试套。
- **文档分层与一致性**：新增 `docs/interfaces/ros2_interfaces.md`、`docs/guides/quickstart.md`，更新 `docs/README.md`、`docs/architecture/overview.md`、`docs/roadmap/current_status.md` 与 `README.md`，消除文档中过时的 `NOT RUN` 矛盾。
- **本轮实测验证结果**：
  - 静态 CI 校验（`compileall` + `check_engineering_consistency.py` + `bash -n scripts/*.sh scripts/**/*.sh`）：**PASS**。
  - 纯 Python CI 14 个测试套（无 ROS 环境）：**14/14 PASS**。
  - `skysentinel-dev` 独立干净隔离构建（10/10 Package）：**PASS（13.0 s）**，`ros2 pkg list` 全部注册。
  - 全量 ROS 2 回归测试：**32/32 测试文件、152/152 用例 PASS（0 失败）**。
  - `scripts/bringup.sh` 运行时验证（隔离 `ROS_DOMAIN_ID=77`）：`kinematic`、`observe_only`（零 `/fmu/in/*` 发布者）、`sitl_control`（无核验 SITL workdir 时 `TAKEOFF` 返回 `accepted=False`）全部 **PASS**，退出后 `RESIDUAL_PROCESSES=0`。

## 遗留风险

历史脚本、Underlay 版本锁定、GCS 正式应用、根项目 LICENSE 选择及 GitHub About/Topics 远端更新仍需后续确认。PX4 控制继续受 `enable_real_control=false` 及现有安全门禁约束；本轮 `sitl_control` 仅验证启动与门禁拦截，不替代在线 SITL 飞行验收（历史 5 目标 SITL 飞行证据见 `Phase2_sitl_acceptance_report.md`）。
