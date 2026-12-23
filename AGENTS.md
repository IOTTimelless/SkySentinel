# SkySentinel 工程规则

## 1. 项目定位与仓库边界

SkySentinel 是基于 ROS 2 Humble、Gazebo Classic 11 与 PX4 SITL 的工业管廊自主巡检无人机仿真 Overlay 工程。

- **正式业务代码**统一位于 `drone_ws/src/` 的 10 个正式 ROS 2 Package；禁止正式 Package 通过 `sys.path.insert` 或 `import scripts` 反向依赖 `scripts/`。
- **`scripts/`** 仅承载构建（`build.sh`）、环境加载（`env.sh`）、统一启动（`bringup.sh`）、一致性校验（`check_engineering_consistency.py`）以及历史实验采集/回放/评分工具，不再承担长期运行的核心业务。
- **Underlay（`/workspace/mid360-uav-sim` / `/data/workspace/mid360-uav-sim`）** 保持只读复用，严禁在本仓库任务中擅自修改 Underlay 源码或配置。
- **当前架构唯一入口**为 [`docs/architecture/overview.md`](docs/architecture/overview.md)；`docs/validation/` 与其他历史架构文档仅作阶段证据保留，不覆盖当前架构。

## 2. 现有 10 个正式 ROS 2 Package 与依赖方向

**禁止重复创建已有职责的包**（例如历史构想中的 `inspection_mission_manager`、`inspection_ai_analyzer` 等已由下方正式包承担）；新增能力应优先归入对应正式包。

| Package | 唯一职责边界 | 允许依赖的方向 |
|---|---|---|
| `sky_sentinel_msgs` | 正式类型化 ROS 2 Msg / Srv 契约（Motion / Mission / Perception） | 仅依赖标准 ROS 2 消息 |
| `sky_sentinel_description` | 无人机 URDF/Xacro、传感器外参权威定义与 TF 启动 | 独立描述包 |
| `sky_sentinel_world` | 工业管廊 Gazebo World、6 类独立工业模型库与资产配置 | 独立场景资产包 |
| `sky_sentinel_gt_plugin` | 50 Hz 仿真时间 Ground Truth C++ 插件（仅评估与可视化） | 仅依赖 Gazebo / ROS 2 |
| `sky_sentinel_mapping` | `WorldAnchor`、坐标变换、三态体素地图、EDT 净空与版本化快照 | 仅依赖标准 ROS 2 / 数学库 |
| `sky_sentinel_exploration` | Mode A（FUEL）探索监督、覆盖率统计与终止判定 | 复用 Underlay Mode A + `sky_sentinel_mapping` |
| `sky_sentinel_navigation` | 分层全局规划适配、净空校验、路径版本仲裁、局部恢复与重规划 | 复用 Underlay Mode B + `sky_sentinel_mapping` |
| `sky_sentinel_motion` | 统一运动后端（`KINEMATIC` / `OBSERVE_ONLY` / `SITL_CONTROL`）、PX4 适配、健康监测与 `SafetyGuard` | `sky_sentinel_msgs`、`sky_sentinel_mapping`、Underlay `px4_msgs` |
| `sky_sentinel_perception` | 相机适配、图像质量门禁、工业设备检测、状态识别与异常诊断 | `sky_sentinel_msgs`、标准传感器消息（**严禁依赖 GT**） |
| `sky_sentinel_mission` | 多目标巡检调度、单设备生命周期、观察对准、断点恢复、报告生成与统一系统 Launch | `sky_sentinel_msgs`、`sky_sentinel_navigation`、`sky_sentinel_perception`、`sky_sentinel_motion`、`sky_sentinel_description` |

## 3. 核心架构与控制权约束

- **分层调用链**：`Mission → Navigation → Motion → PX4 / Gazebo`，禁止跨层越权。
- **Mission 边界**：只负责任务目标、顺序、生命周期、异常处理与结果汇总；**不得**直接发布 `/planning/pos_cmd`、自行做轨迹插值或直接向 `/fmu/in/*` 发控。
- **Motion 唯一控制源**：Motion 是唯一运动执行与安全守卫拥有者；Mission 必须通过 `sky_sentinel_msgs` 的类型化服务（`/sky_sentinel/motion/execute_path`、`/sky_sentinel/motion/command`）调用 Motion 并消费 `/sky_sentinel/motion/status`。Motion 中保留的外部轨迹适配接口仅服务受控历史实验与 Mode A 门控桥接。
- **Underlay 复用原则**：优先直接复用 Underlay 已验证的 Mode A（FUEL、SDFMap、FrontierFinder、LKH TSP、Kinodynamic A*、B-spline）与 Mode B（FAST-LIO2、OctoMap、`LayeredGlobalPlanner`、APF），严禁无必要重写成熟算法。
- **Ground Truth 严格隔离**：GT 只能用于离线误差评估、评分和可视化，**严禁**作为定位估计、导航控制或视觉感知推理的输入。
- **运行模式明确区分**：`KINEMATIC`、`OBSERVE_ONLY`、`SITL_CONTROL` 必须清晰隔离；运动学和观察模式结果严禁表述为 PX4 飞行验收，SITL 仿真结果严禁表述为真实硬件飞行验收。

## 4. 配置、启动与安全门禁

- **启动入口必须按覆盖范围描述**：`scripts/bringup.sh` 当前只启动 Overlay 业务 launch（`skysentinel_full_system.launch.py`），不自动启动 Gazebo、完整传感器栈、Mapping、Mode A 或 Gateway。`scripts/gcs2_kinematic_start.py` 是已有的隔离 KINEMATIC 编排器，负责 Gazebo、TF、Motion、可选 Navigation、Perception、Mission 和 Gateway。阶段脚本仅用于历史证据复现，除非源码审计确认其仍是当前入口。
- **路径与环境**：Underlay 路径通过 `SKY_SENTINEL_UNDERLAY_ROOT` 指定；依赖缺失时 fail-closed，禁止在正式包内硬编码容器或宿主机绝对路径。
- **安全门禁（fail-closed）**：仓库所有配置中的 `enable_real_control` 必须保持 `false`；PX4 控制必须通过预检与唯一控制源检查，禁止通过关闭检查或放宽阈值掩盖故障。
- **进程与安全红线**：运行实例使用独立日志目录并按启动归属精确回收进程，禁止宽泛 `pkill`/`killall`。禁止连接真实硬件、执行物理飞行、修改未经审批的 PX4 安全参数或修改宿主机环境。

## 5. 开发、测试与 Git 规范

- 修改前先核对 `git status --short`、最近提交、相关包配置与真实调用链，保护用户已有未提交修改。
- 改动后至少通过分层测试入口 `./scripts/run_tests.sh --tier all-ci`（L0–L4 层级定义见 [`tests/README.md`](tests/README.md)），等价覆盖：
  - `python3 -m compileall -q drone_ws/src scripts tests`
  - `python3 scripts/check_engineering_consistency.py`
  - `bash -c 'shopt -s globstar nullglob; bash -n scripts/*.sh scripts/**/*.sh'`
  - 相关 `pytest` 单元测试；涉及 ROS 2 包改动时在 `skysentinel-dev` 执行 `colcon build` 与对应 `--tier L2` 回归测试。
- 任何经用户授权的 Underlay 补丁必须以可复现 `diff -u` 归档至 [`dependencies/patches/`](dependencies/patches/) 并同步 [`dependencies/versions.yaml`](dependencies/versions.yaml) 与 [`dependencies/README.md`](dependencies/README.md)。
- 严格区分 `PASS / FAIL / BLOCKED / NOT RUN`，未运行的测试必须如实标为 `NOT RUN`。
- 每个聚焦改动创建独立本地 Commit（Conventional Commits 风格）并同步更新 `CHANGELOG.md`；禁止 `git reset --hard`、`git clean -fd`、`--amend` 或删除历史实验证据。
- **未经用户明确授权**，严禁 `git push`、修改 GitHub 远端配置/Release、修改 Underlay、重建 Docker 容器或安装系统级依赖。

## 运行实例与 GCS

- 每个仿真实例必须使用独立的 ROS Domain、Gazebo URI、日志目录和 Gateway 端口，并保存实例状态或 PID 清单。停止时只回收本次实例创建的进程组，不使用宽泛 `pkill` 或 `killall`。
- Zone A 探索与 Zone C 巡检必须显式绑定各自的 World、地图 revision、坐标系、出生点、Home/Landing Pad 和任务清单。不得把 A 区地图用于 C 区巡检。
- GCS 正式代码位于 `apps/ground_station/frontend/`、`gateway/` 和 `contracts/`。`prototype/` 只作为独立 MOCK 视觉参考，不得进入真实 ROS 链路。
- Gateway 只能使用已核实的 ROS 2 类型、Topic、Service 和 Action。前端不得发布 `/fmu/in/*`、调用 Gazebo 状态修改服务或伪造控制成功反馈。
- `OBSERVE_ONLY` 必须保持只读。控制接口必须经过服务端模式、健康状态、请求幂等、路径/地图版本和 Motion 安全门禁检查。

## 6. 文档维护规则

- 功能、接口或架构变更需同步更新 [`docs/architecture/overview.md`](docs/architecture/overview.md)、[`docs/interfaces/ros2_interfaces.md`](docs/interfaces/ros2_interfaces.md)、[`docs/roadmap/current_status.md`](docs/roadmap/current_status.md) 与 [`CHANGELOG.md`](CHANGELOG.md)。
- `README.md` 只陈述已证实能力、明确验证边界与已知限制，不夸大完成度，不保留过时占位符或重复章节。

## 7. 仓库资产治理

- 普通 `build/`、`install/`、`log/`、`logs/`、`__pycache__/`、测试缓存、GCS 运行数据库和媒体目录不得提交。
- 新工具必须有明确职责和复用价值。临时验证脚本放入实验目录或验证证据目录，不扩张正式运行入口。
- 新功能优先更新现有权威文档。废弃实现应删除或在归档索引中说明替代关系。
- 阶段验收保留正式报告、失败记录和必要证据，清理可重新生成的中间产物。
- 每次提交前检查暂存文件列表，禁止无差别 `git add .`。
- 功能、接口、架构、启动方式或验收状态发生变化时，在同一交付批次检查相关 README、架构、接口、部署、验收文档和 CHANGELOG。历史验收报告保留原始 PASS、FAIL、BLOCKED 和 NOT RUN 结论。

## Ground Control Station (GCS)

GCS 源码维护在 apps/ground_station/，不得创建第二个 ROS 2 工作空间或复制 Underlay。冻结原型位于 apps/ground_station/prototype/，正式运行链路为 frontend -> gateway -> ROS 2。

GCS 默认先以 OBSERVE_ONLY 验证真实 ROS 反馈。Gateway 不能创建 /fmu/in/* 发布者、调用 Gazebo 状态修改服务代替业务控制或直接控制 PX4。UI 不伪造状态，缺失或过期数据显示 N/A / offline。GT 只用于评估与可视化。任务写接口需经过 Motion 安全门禁和单独授权。

GCS 开发不依赖 ChatGPT Sites、Figma、AI 账号或云服务。正式页面、Gateway、contracts、测试和 GCS 文档都由本仓库管理；原型仅作视觉基线并明确标记 MOCK。
