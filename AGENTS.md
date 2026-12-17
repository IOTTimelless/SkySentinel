# SkySentinel 工程规则

## 项目边界

SkySentinel 是 ROS 2 / Gazebo Classic / PX4 SITL 工业管廊巡检仿真 Overlay。正式源码位于 `drone_ws/src`；`scripts/` 只放构建、启动、环境、实验采集、回放和评分工具。Underlay（FAST-LIO2、FUEL、OctoMap、PX4 等）只读复用，不在本仓库修改。

当前架构唯一入口是 [`docs/architecture/overview.md`](docs/architecture/overview.md)。历史阶段报告保留在 `docs/validation/`，必须按其中的版本和 PASS/BLOCKED/NOT RUN 边界引用。

## 架构约束

- Mission 只负责任务目标、顺序、生命周期和结果汇总。
- Navigation 负责路径生成、版本和重规划。
- Motion 是唯一运动执行和安全控制拥有者；Mission 通过 `sky_sentinel_msgs` 的 typed services 调用 Motion，并消费 `MotionStatus`。
- 正式 Mission 不得发布 `/planning/pos_cmd`、插值轨迹或直接操作 PX4。Motion 中的遗留外部轨迹适配器只服务历史实验。
- Ground Truth 只用于评价和可视化，不能进入定位、导航、控制或感知推理。
- KINEMATIC、OBSERVE_ONLY、SITL_CONTROL 必须明确区分；运动学和观察模式不能写成 PX4 飞行验收。
- 不重复实现 Underlay 算法，不为形式创建空包。

## 配置、启动与资源

- 新运行使用 `scripts/bringup.sh`；阶段脚本仅用于证据复现。
- Underlay 路径通过 `SKY_SENTINEL_UNDERLAY_ROOT` 配置；缺少依赖时 fail-closed，不写入临时绝对路径。
- 系统配置放根 `config/`，包参数放各包 `config/`，任务示例放 `examples/missions/` 或任务包配置。
- 机器人外参、碰撞几何和工业模型保持现有权威来源；修改必须有实验依据。
- 运行实例必须有独立日志目录，关闭进程按启动归属回收，禁止宽泛 `pkill`/`killall`。

## ROS 2 与安全

消息必须带明确时间戳和坐标系；长任务优先使用可取消的 Action，现有服务契约不得无说明替换。PX4 控制必须通过现有安全门禁，单实例只有一个有效控制源；不得通过关闭检查掩盖故障。禁止连接真实硬件、真实飞行或修改宿主机环境。

## 开发、测试与 Git

修改前查看 `git status --short`、最近提交、相关包配置和调用链，保护用户已有修改。优先小范围、可回滚的改动。至少执行相关 Python 语法/单元检查；可用时执行 `colcon build --packages-select`，再按条件做 Gazebo、ROS 2 和 SITL 验证。未运行的测试必须标注 `NOT RUN`。

每个独立改动使用一个聚焦的本地 commit，提交前检查 diff 和暂存内容。禁止 `git reset --hard`、`git clean -fd`、amend、强制推送、改写历史和删除实验数据。未经明确授权不得 Push、发布 Release、修改远端设置、改 Underlay、重建容器或安装系统级依赖。

## 文档维护

功能变更同步更新现有模块文档和 CHANGELOG；只有独立架构决策才新增 ADR，只有真实验收才新增验收报告。README 只描述已证实能力和清晰限制；不要把目标架构、历史结果或受控仿真指标写成当前现场能力。
