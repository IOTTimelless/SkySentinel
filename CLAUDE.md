# CLAUDE.md

本文件为 Claude 在 SkySentinel 仓库中工作的入口说明。**工程规则的权威来源是 [`AGENTS.md`](AGENTS.md)**，每次任务开始前必须先读取并遵守；本文件只补充协作方式和快速索引，二者冲突时以本文件"协作覆盖项"为准，其余以 `AGENTS.md` 为准。

## 1. 项目速览

- ROS 2 Humble + Gazebo Classic 11 + PX4 SITL v1.14.3 的工业管廊自主巡检无人机仿真 Overlay 工程。
- 仓库根：`/data/workspace/SkySentinel`；正式业务代码：`drone_ws/src/`。
- 只读 Underlay：`/workspace/mid360-uav-sim`（容器内）/ `/data/workspace/mid360-uav-sim`（宿主），通过 `SKY_SENTINEL_UNDERLAY_ROOT` 指定，**严禁修改**。
- 当前架构唯一入口：[`docs/architecture/overview.md`](docs/architecture/overview.md)；`docs/validation/` 只是历史阶段证据。
- GCS：`apps/ground_station/`（frontend → gateway → ROS 2），`prototype/` 仅为 MOCK 视觉参考；另见 [`apps/ground_station/AGENTS.md`](apps/ground_station/AGENTS.md)。

### ROS 2 Package（`drone_ws/src/`）

| Package | 职责 |
|---|---|
| `sky_sentinel_msgs` | Msg / Srv 类型化契约 |
| `sky_sentinel_description` | URDF/Xacro、TF、传感器外参 |
| `sky_sentinel_world` | Gazebo World、工业模型与资产 |
| `sky_sentinel_gt_plugin` | 50 Hz GT 插件（**仅评估/可视化**） |
| `sky_sentinel_mapping` | WorldAnchor、坐标变换、三态体素、EDT 净空、版本化快照 |
| `sky_sentinel_exploration` | Zone A Mode A（FUEL）探索监督与终止判定 |
| `sky_sentinel_navigation` | 全局规划适配、净空校验、路径仲裁、局部恢复、地图交接 |
| `sky_sentinel_motion` | 统一运动后端、PX4 适配、健康监测、SafetyGuard |
| `sky_sentinel_perception` | 相机、图像质量、设备检测、异常诊断（**严禁依赖 GT**） |
| `sky_sentinel_mission` | Zone C 巡检调度、目标生命周期、报告、统一系统 Launch |
| `sky_sentinel_gcs_core` | C++17 GCS 核心引擎（见下方"已知文档差异"） |

## 2. 不可违反的红线（摘要，完整版见 AGENTS.md §3–§4）

1. 调用链固定：`Mission → Navigation → Motion → PX4 / Gazebo`，禁止跨层。
2. Mission 不得发布 `/planning/pos_cmd`，不得向 `/fmu/in/*` 发控；只能通过 `/sky_sentinel/motion/execute_path`、`/sky_sentinel/motion/command` 调 Motion。
3. Motion 是唯一运动执行与安全保护拥有者。
4. GT 只用于评估、评分、可视化；Perception 与控制链路严禁使用 GT。
5. `enable_real_control` 始终为 `false`；不连接真实无人机或硬件。
6. 不修改 Underlay；不用宽泛 `pkill` / `killall`，只按实例 PID / 进程组精确回收。
7. 不通过关闭安全检查、放宽阈值、删除或改写测试来掩盖问题。
8. 不创建与现有职责重复的 Package；优先复用 Underlay 成熟算法（FUEL、FAST-LIO2、OctoMap、LayeredGlobalPlanner、APF）。
9. Zone A 与 Zone C 必须显式绑定各自的 World、地图 revision、坐标系、出生点和任务清单，不得把 A 区地图用于 C 区巡检。
10. `KINEMATIC` / `OBSERVE_ONLY` / `SITL_CONTROL` 结果严格区分表述；SITL 结果不得说成真机验收。

## 3. 协作覆盖项（用户指定，优先于 AGENTS.md）

- **Git**：未经用户明确说"提交"或"推送"，不得执行 `git commit`、`git push`；任何时候都不得执行 `git reset --hard`、`git clean -fd`、`--amend`。AGENTS.md §5 中"每个聚焦改动创建独立本地 Commit"改为：**准备好提交范围和 Conventional Commits 提交信息，等待授权**。
- **修改前**：读 `AGENTS.md` → `git status --short` → 查真实调用链和接口实现（不按文件名猜行为）→ 保护用户未提交修改。
- **复杂任务先给中文计划**，至少包含：需求边界、已核实的源码事实、最小可行方案、修改文件和函数、异常处理、测试方案、验收标准、遗留风险。计划确认后再改代码。简单问题可直接处理，但仍需先检查调用链。
- **排障输出**区分：已确认事实 / 推测原因 / 已排除项 / 待验证事项 / 下一步行动。
- **语言**：默认简体中文，结论先行。不编造日志、测试结果、文件内容或验证结论。

## 4. 常用命令

```bash
# 构建（skysentinel-dev 容器内）
export SKY_SENTINEL_UNDERLAY_ROOT=/workspace/mid360-uav-sim
./scripts/build.sh && source ./scripts/env.sh

# 测试（见 tests/README.md）
./scripts/run_tests.sh --tier all-ci   # L0 + L1，所有改动的最低要求
./scripts/run_tests.sh --tier L2       # 涉及 ROS 2 包时，容器内执行
SKY_SENTINEL_RUN_L3=1 ./scripts/run_tests.sh --tier L3   # Gazebo KINEMATIC 闭环
# L4（PX4 SITL）默认门禁阻断，需单独授权

# 启停（Web 地面站 http://127.0.0.1:8769）
./start.sh            # 默认 zone_c_inspection；--headless / --no-autostart
./stop.sh             # 自定义端口：--port <port> 或 GCS_PORT

# 手动 Profile（调试）
./scripts/skysentinel.sh preflight|start|status|stop --profile zone_a_exploration|zone_c_inspection
```

测试结果只能标记为 `PASS` / `FAIL` / `BLOCKED` / `NOT RUN`；未执行的一律 `NOT RUN`。缺依赖时 `run_tests.sh` 返回 3，门禁阻断返回 4，都不算通过。

## 5. 真实仿真验收要求

涉及完整功能时优先做 Gazebo + PX4 SITL 端到端验证，不能只凭单元测试或静态分析宣称完成。流程：启动 → 检查 Gateway / ROS 2 / Gazebo / PX4 / GCS → 起飞进入 `READY_HOVER` → 执行任务 → 检查地图、路径、运动和安全状态 → 检查异常与恢复 → 用仓库脚本精确停止本实例 → 保存日志和报告。

**Zone A（默认区域探索）**：不依赖自定义 polygon；无 `safety_failure:ev_lost`；短暂状态抖动不误触发安全中止；探索自然结束后不长期停在错误状态；`map_handover.state == READY` 且 reason 含 `certified exploration snapshot bound`；交接后可路径规划；失败时保留明确原因和日志证据。

**Zone C（`zone_c_inspection`）**：Runtime 达到 `READY`；地图与任务目标正常加载；可路径规划并启动巡检；Mission 只经 Navigation 和 Motion 执行；无 Mission 越权、无 GT 输入；失败返回明确错误状态。

## 6. 代码与文档规范

- 遵循现有风格，小范围修改，不做无关重构；关注线程安全、状态生命周期、超时、异常、资源释放。
- `core/` 纯逻辑层不得依赖 ROS 消息包或 `scripts/`（由 `scripts/check_engineering_consistency.py` 强制）；正式包不得 `import scripts`。
- C++ 头文件中的类与 public/protected 成员写 Doxygen 注释；关键逻辑注释说明原因、协议映射、状态回滚和安全边界。
- 接口或架构变更同步更新 `docs/architecture/overview.md`、`docs/interfaces/ros2_interfaces.md`、`docs/roadmap/current_status.md`、`CHANGELOG.md`。
- 不提交 `build/`、`install/`、`log/`、`logs/`、`__pycache__/`、GCS 运行数据库与媒体目录；禁止 `git add .`。
- 搜索代码时排除 `build/`、`install/`、`log/`、`logs/`（含 `logs/*clean_checkout*` 下的仓库副本）、`apps/qgc_gcs/upstream/`，避免读到过期副本。

## 7. 完成汇报格式

1. 完成了什么 2. 修改了哪些文件 3. 测试命令和结果 4. 真实仿真验证结果 5. 遗留问题 6. 建议的提交范围和提交信息

## 8. 已知文档差异（待用户确认）

- `AGENTS.md` 和 `README.md` 写的是"10 个正式 ROS 2 Package"，但 `drone_ws/src/` 实际还有 `sky_sentinel_gcs_core`（C++17 GCS 核心引擎，见 `docs/architecture/gcs_cpp_refactor_plan.md`）。
- `AGENTS.md` §5 要求每个改动创建本地 Commit，与用户的"未授权不得 commit"冲突，以用户要求为准（见 §3）。
