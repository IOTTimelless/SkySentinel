# Engineering Consolidation 验收报告

日期：2026-12-17
仓库：`/data/workspace/SkySentinel`
基线：`main`，改造前 HEAD `735f72f`

## 基线

当前 checkout 包含 10 个 ROS 2 package、约 98 个源码/配置文件、409 个 Markdown 文件（包含历史报告）以及 Phase 2、M0–M6 日志和测试材料。工作区在改造前无未提交修改。仓库历史最近提交记录了 10 包干净构建和 130/130 自动化回归，但该结果属于历史证据。

## 本次收敛

- Mission 删除直接发布 `/planning/pos_cmd` 的业务路径和本地插值后备链路；统一通过 `ExecutePath`、`MotionCommand` 与 `MotionStatus` 与 Motion 交互。
- 新增 `scripts/bringup.sh`，统一 `kinematic|observe_only|sitl_control` 运行入口；历史阶段脚本保留为证据复现工具。
- `scripts/env.sh`、`scripts/build.sh` 支持 `SKY_SENTINEL_UNDERLAY_ROOT`，缺少 Underlay 时 fail-closed。
- 日志默认路径改为 checkout 相对路径，减少容器绝对路径耦合。
- 新增当前架构唯一入口、文档索引、状态/技术债务和依赖复现边界说明。

## 验证

- Python 语法检查：`inspection_mission_node.py` 通过。
- 自动化测试：`NOT RUN`；当前执行环境没有 `pytest` 模块，亦未启动 ROS/Gazebo/PX4。
- Overlay build、完整仿真、SITL 和物理飞行：`NOT RUN`。

## 遗留风险

历史脚本、Underlay 版本锁定、GCS 正式应用和完整 CI 仍需后续独立收敛。PX4 控制继续受现有安全门禁约束。本报告不把历史运行记录重新宣称为本次改造后的新验收。
