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

## 遗留风险

历史脚本、Underlay 版本锁定、GCS 正式应用和 GitHub Actions 远端重跑仍需后续确认。PX4 控制继续受现有安全门禁约束；本次 SITL_CONTROL 只验证启动模式和门禁路径，没有伪造飞行验收。M4/M5/M6 结果来自本次容器复验，不能外推到真实工业环境。
