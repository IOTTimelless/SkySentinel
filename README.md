# SkySentinel — 自主工业巡检无人机软件仿真系统

SkySentinel 是一套面向工业管廊巡检场景的模块化自主无人机软件仿真系统（ROS 2 Humble Overlay 工程）。项目在复用只读 Underlay（Gazebo Classic 11、PX4 SITL、Livox Mid-360、FAST-LIO2、FUEL / Mode B 规划）的基础上，自研实现了**地图版本治理、路径净空与仲裁、统一安全运动控制、工业设备视觉感知、多目标巡检编排、Web 地面站、SQLite 巡检档案管理与 L0–L4 分层测试体系**。

> **能力与验证边界声明**
> - **自研与复用边界**：FAST-LIO2、FUEL（SDFMap / FrontierFinder / LKH TSP / Kinodynamic A* / B-spline）、PX4 SITL、OctoMap 及基础仿真模型均来自只读 Underlay 或第三方开源项目，**并非本项目原创算法**。
> - **验证范围**：本仓库严格区分 **Gazebo `KINEMATIC` 回归仿真**、**PX4 `OBSERVE_ONLY` 只读遥测** 与 **PX4 `SITL_CONTROL` 闭环仿真**。项目**未进行、也不声称物理真机实飞验收**，仓库所有配置中的 `enable_real_control` 默认并保持 `false`。
> - **复现前提**：当前工程依赖外部只读 Underlay 归档（`UAV Simulation.tar.xz`）与本地 Docker 镜像 `mid360-uav-sim:humble-jammy`，**不是独立新宿主机完全开箱即用包**；详见 [`dependencies/README.md`](dependencies/README.md)。

---

## 1. 核心能力与自研工程价值

| 领域 | SkySentinel 自研 Overlay 能力 | 复用的 Underlay / 第三方能力 |
|---|---|---|
| **场景与真值** | 工业管廊 World、6 类可切换异常设备资产、50 Hz 仿真时间 GT 插件（仅评估/可视化） | Gazebo Classic 11、PX4 `iris_mid360` 基础模型与 Mesh |
| **建图与定位** | 一次性 `WorldAnchor`、纯 NumPy 三态体素地图、EDT 净空计算、版本化地图快照 | Livox Mid-360 仿真、FAST-LIO2 里程计 |
| **探索与导航** | Mode A 探索监督与终止判定、分层规划适配、扫掠球体净空复核、路径版本仲裁与有界恢复 | Mode A（FUEL）、Mode B（OctoMap / 分层 3D 全局规划 / APF） |
| **运动与安全** | `sky_sentinel_msgs` 统一契约、13 态运动状态机、`SafetyGuard`、`KINEMATIC` / `OBSERVE_ONLY` / 门控 `SITL_CONTROL` | PX4 SITL `v1.14.3`、Micro XRCE-DDS Agent、`px4_msgs` |
| **视觉感知** | 相机质量门禁、工业设备检测、状态/读数/异常识别（含 `UNKNOWN` 拒识，零 GT 推理依赖） | OpenCV、Gazebo 相机传感器 |
| **任务与报告** | 多目标优先级调度、异步 `START` / 取消 / 暂停恢复、失败重试、返航与 JSON/MD/HTML 报告 | 标准 ROS 2 通信与定时器 |
| **地面站与归档** | Web 地面站（REST/SSE 实时监控、人工复核）、SQLite 巡检档案、SHA-256 原子媒体写入、`mission_id` 端到端关联 | Python 标准库 / `sqlite3` / `http.server` |

**工程质量与架构亮点**：
- **分层解耦**：`core/` 纯逻辑层与 `ros_interface/` 适配器分离，由 `scripts/check_engineering_consistency.py` 强制禁止 `core/` 依赖 ROS 消息包或反向依赖 `scripts/`。
- **单向控制权与可靠性**：`Mission → Navigation → Motion` 唯一控制源；`InspectDevice.srv` / `PerceptionResult.msg` 携带 `mission_id` 实现端到端关联，防止迟到视觉结果污染新任务。
- **C++ 与进程治理**：`GroundTruthPlugin` 析构期加锁防护与 `read_tree` 边界检查；统一 Runtime Profile 启动/停止入口按进程归属精确回收，禁止宽泛 `pkill`/`killall`。
- **可追溯治理**：L0–L4 分层测试入口、GitHub Actions 无 ROS CI 闭环、3 个已授权 Underlay 退出补丁归档与 SHA-256 验收证据索引。

---

## 2. 项目演示

| 工业管廊 Gazebo 仿真场景 | Mid-360 / FAST-LIO2 RViz 视图 |
|---|---|
| ![Gazebo 工业管廊场景](docs/development/images/m05-acceptance-gazebo.png) | ![RViz 点云与定位视图](docs/development/images/m05-acceptance-rviz.png) |

| 飞行监控（单路机载 RGB 相机与实时遥测） | 飞行分析（`.ulg` 懒加载多通道时序曲线） |
|---|---|
| ![飞行监控单路相机](docs/validation/images/l4_20261226/01_flight_monitor_single_camera.png) | ![飞行日志分析工作台](docs/validation/images/l4_20261226/04_flight_logs_workbench.png) |

| Zone A 自主探索与地图交接 READY（2026-12-26 L4） | 交接后免手动下降直接规划预览（2026-12-26 L4） |
|---|---|
| ![Zone A 交接就绪](docs/validation/images/l4_20261226/02_zone_a_handover_ready.png) | ![交接后直接规划](docs/validation/images/l4_20261226/03_zone_a_direct_plan_preview.png) |

| Zone C `PT1–PT5` 自定义五点规划（2026-12-26 L4） | Zone C 自动巡检执行就绪（2026-12-26 L4） |
|---|---|
| ![Zone C 五点规划](docs/validation/images/l4_20261226/05_zone_c_5_points_plan.png) | ![Zone C 自动巡检](docs/validation/images/l4_20261226/06_zone_c_auto_inspection.png) |

| 异常设备视觉样例（T2 阀门泄漏 / T4 压力表超压） | `PT1` 机载相机实测观测（自由空间诚实 `UNKNOWN`） |
|---|---|
| ![T2 阀门异常](docs/development/images/m03-T2-anomaly.jpg) ![T4 压力表超压](docs/development/images/m03-T4-anomaly.jpg) | ![PT1 观测标注图](docs/validation/images/l4_20261226/07_zone_c_pt1_annotated.jpg) |

- **L4 PX4 SITL 仿真验收（2026-12-26，非真机验收）**：[L4 验收报告](docs/validation/L4_sitl_acceptance_report.md) · [Zone C L4 主报告 JSON](docs/validation/evidence/l4_20261226/zone_c_l4_report_v3.json) · [Zone A ULog 审计 JSON](docs/validation/evidence/l4_20261226/zone_a_ulog_audit.json) · [Zone C `PT1–PT5` 巡检报告](docs/validation/evidence/l4_20261226/gcs2_193ef7fa641349ce83631d66acc1ca96_inspection_report.json)
- **自主探索与地图交接（KINEMATIC 连续录像）**：[GCS-4 Zone A 连续浏览器录像](docs/validation/evidence/gcs4/browser_demo_a_20261223/browser_demo_a_continuous_20261223.mp4) · [M3 探索到导航录像](docs/validation/m3/rviz.mp4)
- **自动导航与多设备巡检（KINEMATIC 连续录像）**：[GCS-4 Zone C 连续浏览器录像](docs/validation/evidence/gcs4/browser_demo_c_20261223/browser_demo_c_continuous_20261223.mp4) · [M2-Final 规划录像](docs/validation/m2final/demo2/rviz.mp4)
- **历史识别、归档与报告样例**：[GCS-4 Zone C HTML 报告](docs/validation/evidence/gcs4/browser_demo_c_20261223/gcs2_303003db691141cdacd3734822548ddd.html) · [GCS-4 Zone C JSON 报告](docs/validation/evidence/gcs4/browser_demo_c_20261223/gcs2_303003db691141cdacd3734822548ddd.json) · [Phase 2 SITL 5 目标巡检报告](docs/validation/phase2/skysentinel_phase2_sitl_inspection_01_inspection_report.html)
- **桌面端 QGC 地面站图文指南**：[SkySentinel GCS 使用文档](docs/guides/SkySentinel_GCS_User_Guide.md)（全中文化 HUD + 高德在线底图切换）

更多原始证据、大小与 SHA-256 校验值见 [`docs/validation/evidence_index.md`](docs/validation/evidence_index.md)。

---

## 3. 系统架构

```mermaid
flowchart TB
  subgraph GCS["Web 地面站（apps/ground_station）"]
    UI["Frontend UI\n实时监控 / 任务控制 / 人工复核"]
    GW["Gateway (REST / SSE)\n健康检查 / 媒体原子写入"]
    DB[("SQLite ArchiveStore\n任务 / 检测 / 媒体 SHA-256")]
    UI <-->|"HTTP / SSE"| GW
    GW <--> DB
  end

  subgraph OVERLAY["SkySentinel Overlay（11 个正式 ROS 2 Package）"]
    MISS["sky_sentinel_mission\n多目标调度 / 生命周期 / 报告"]
    PERC["sky_sentinel_perception\n图像质量门禁 / 检测 / 异常诊断"]
    NAV["sky_sentinel_navigation\n分层规划适配 / 净空 / 版本仲裁"]
    MAP["sky_sentinel_mapping\nWorldAnchor / 三态体素 / 快照"]
    EXP["sky_sentinel_exploration\nMode A 探索监督与终止"]
    MOT["sky_sentinel_motion\n统一运动执行 & SafetyGuard"]
    MSGS["sky_sentinel_msgs\nMsg / Srv 类型化契约"]
    GT["sky_sentinel_gt_plugin\n50 Hz GT（仅评估/可视化）"]
    GCSCORE["sky_sentinel_gcs_core\nC++17 GCS 状态与规划引擎"]
    ASSETS["sky_sentinel_description &\nsky_sentinel_world"]
  end

  subgraph UNDERLAY["只读 Underlay & 仿真飞控"]
    ALG["FAST-LIO2 · Mode A (FUEL)\nMode B (OctoMap / Layered Planner / APF)"]
    GZ["Gazebo Classic 11\n工业管廊 + Mid-360 / IMU / RGB"]
    PX4["PX4 SITL v1.14.3\nMicro XRCE-DDS Agent"]
  end

  GW <-->|"ROS 2 Service / Topic\n(mission_id 关联)"| MISS
  GW <-->|"状态 / 图像 / 感知"| PERC
  ASSETS --> GZ
  GZ --> ALG
  GZ --> GT
  GZ --> PERC
  ALG --> MAP
  MAP --> EXP
  MAP --> NAV
  EXP --> NAV
  NAV --> MISS
  PERC -->|"PerceptionResult (mission_id)"| MISS
  MISS -->|"ExecutePath / MotionCommand"| MOT
  MOT -.->|"KINEMATIC 回归后端"| GZ
  MOT -->|"OBSERVE_ONLY / 门控 SITL_CONTROL"| PX4
  PX4 <--> GZ
```

- **唯一控制权边界**：`Mission` 不直接发布 `/planning/pos_cmd` 或触碰 PX4；`Gateway` 不创建 `/fmu/in/*` 发布者；`Motion` 是唯一运动执行与安全守卫模块。
- **Ground Truth 隔离**：`sky_sentinel_gt_plugin` 严格仅用于离线误差评估与可视化，绝不参与定位、导航或视觉感知推理。
- 详细架构与接口说明见 [`docs/architecture/overview.md`](docs/architecture/overview.md) 与 [`docs/interfaces/ros2_interfaces.md`](docs/interfaces/ros2_interfaces.md)。

---

## 4. 快速开始（已验收 KINEMATIC Profile）

前置条件：Ubuntu 22.04、ROS 2 Humble、Gazebo Classic 11，以及已就绪的只读 Underlay 与 `skysentinel-dev` 容器（环境与版本边界见 [`dependencies/README.md`](dependencies/README.md) 与 [`dependencies/versions.yaml`](dependencies/versions.yaml)）。

1. **获取源码**：
   ```bash
   git clone https://github.com/IOTTimelless/SkySentinel.git
   cd SkySentinel
   ```
2. **准备 Underlay 路径**：默认容器内路径为 `/workspace/mid360-uav-sim`，可通过环境变量 `SKY_SENTINEL_UNDERLAY_ROOT` 覆盖。若需复现 Mode A 干净退出，须先按 [`dependencies/README.md`](dependencies/README.md) 检查并应用 3 个归档补丁。
3. **构建 Overlay**（在 `skysentinel-dev` 内）：
   ```bash
   export SKY_SENTINEL_UNDERLAY_ROOT=/workspace/mid360-uav-sim
   ./scripts/build.sh
   source ./scripts/env.sh
   ros2 pkg list | grep '^sky_sentinel_'
   ```
4. **一键启动系统（推荐）**（在 `skysentinel-dev` 内）：
   ```bash
   ./start.sh
   ```
   `start.sh` 会自动检查只读 Underlay 和 Overlay 构建新鲜度，在 `http://127.0.0.1:8769` 启动常驻 Web 地面站，并默认启动 `zone_c_inspection` 的 Gazebo 仿真、Gazebo 窗口和 RViz2。两个窗口跟随场景切换和停止；无需图形窗口时使用 `./start.sh --headless`，仅启动地面站待机时使用 `./start.sh --no-autostart`。图形模式需要容器可访问宿主 X11 显示。
5. **访问 Web 地面站**：浏览器打开唯一入口 `http://127.0.0.1:8769`，通过顶部场景控制栏直接启动、停止、切换 **C区工业巡检（Zone C）** 与 **A区自主探索（Zone A）**、查看实时状态/健康诊断、发起任务或导出报告（无需在终端切换 Profile）。
6. **正常停止系统**：
   ```bash
   ./stop.sh
   ```
   会先优雅停止当前仿真场景，再停止常驻 Gateway，完整保留 SQLite 巡检档案与运行日志（若使用自定义端口，可传 `--port <port>` 或设置 `GCS_PORT`）。

> **高级 / 调试用法（手动 Profile 入口）**：如需独立预检、指定单场景脚本或隔离测试，仍可使用旧 CLI：
> ```bash
> ./scripts/skysentinel.sh preflight --profile zone_c_inspection
> ./scripts/skysentinel.sh start --profile zone_c_inspection   # 或 zone_a_exploration
> ./scripts/skysentinel.sh status
> ./scripts/skysentinel.sh stop
> ```
> 若仅启动 Overlay 业务组合 Launch（不含 Gazebo / Mapping / Gateway），可使用 `SKY_SENTINEL_MOTION_BACKEND=kinematic|observe_only ./scripts/bringup.sh`。完整部署与端口/目录覆盖参数见 [`docs/deployment/SkySentinel_Deployment_Guide.md`](docs/deployment/SkySentinel_Deployment_Guide.md)。

---

## 5. 测试与验收

### L0–L4 分层测试体系

统一入口 `./scripts/run_tests.sh --tier <L0|L1|L2|L3|L4|all-ci>`（详情见 [`tests/README.md`](tests/README.md)）：

| 层级 | 测试范围 | 执行环境 | 当前状态（2026-12-26 实测） |
|---|---|---|---|
| **L0** | Python 语法、架构边界、配置 SSOT、文档死链、Shell 语法 | 通用 CI（无 ROS） | **PASS** |
| **L1** | 纯逻辑单元测试（`41` 文件 / `230 passed` + `test_gcs_core` `10/10`） | 通用 CI（无 ROS） | **PASS** |
| **L2** | ROS 2 节点与接口集成测试（`13` 文件 / `43 passed in 12.84s`） | `skysentinel-dev` | **PASS** |
| **L3** | 隔离 headless Gazebo 健康门禁闭环冒烟（`zone_c_inspection`, `41s`） | `skysentinel-dev` | **PASS** |
| **L4** | PX4 SITL 仿真验收与 ULog 自动审计（默认未授权返回 `exit 4`；显式 `SKY_SENTINEL_RUN_L4=1` 执行） | `skysentinel-dev`（仿真，非真机） | **PASS**（`220.42s`，`5/5` 零重试） |

此外，`sky_sentinel_mapping` C++ `ament_cmake_gtest` 基线 `6/6` 通过。远程 GitHub Actions（`.github/workflows/consistency.yml`）覆盖 `L0` + `L1`；本地最新未推送提交的远端 CI 状态在推送前为 **`PENDING`**。本地日志可用 `./scripts/cleanup_logs.sh --dry-run` 预览清理策略。

### 关键验收状态与已知限制

- **L4 PX4 SITL 仿真验收（2026-12-26，非真机验收）**：**`PASS`**
  - **Zone C `PT1–PT5` 闭环**（`gcs2_193ef7fa641349ce83631d66acc1ca96`，总耗时 `220.42s`，巡检 `143.64s`）：`COMPLETED`，`5/5` 零重试、`failed=0`、`returned_home=true`（`returned_landed_disarmed`）；`ROS_DOMAIN_ID=204` 运行态实测 `/planning/pos_cmd` 无发布者，`/fmu/in/*` 仅由 `sky_sentinel_sitl_motion_node` 唯一发布。
  - **Zone A 探索与自动交接**：`SETTLING_ALTITUDE` 自动将悬停高度从 `2.43 m` 降回认证层 `2.21 m` 后切至 `READY`，前端免手动下降直接规划成功（`121` 采样点，`19.01 m`）；ULog（`03_26_06.ulg` 与 `05_01_54.ulg`）均满足 `neg_dt=0`、`zero_dt=0`、`vision_data_stopped=0`、`cs_ev_pos/hgt` 全程 `1`、`dead_reckoning=0.0s`、零空中 reset。
  - **Web GCS 修复与性能**：飞行监控去重为单路「机载 RGB 相机」面板；`/api/flight-logs` 改用 `stat` + 魔数头快速列表与单文件懒加载解析（LRU 上限 `2`）。
- **GCS-1 至 GCS-4（`KINEMATIC` 边界）**：**`PASS`**（含 Zone A 探索与地图交接、Zone C 连续巡检、Mode A 全部 5 节点干净退出 `0`）。
- **P2-Final 可靠性与关联验证（`KINEMATIC`）**：**3/3 自动巡检 `COMPLETED`**、**10 分钟（`605.1s`）混合生命周期验证 `PASS`**、SQLite 与媒体 SHA-256 完整性 `issues=[]`。
- **尚未完整验证 / 超出范围**：
  - **真机硬件 / 物理飞行**：`NOT RUN / OUT_OF_SCOPE`（`enable_real_control` 始终为 `false`）。
  - **L4 本轮实时故障注入重跑**：`NOT RUN`（历史故障注入证据见 [`Phase2_sitl_acceptance_report.md`](docs/validation/Phase2_sitl_acceptance_report.md) 与 [`M0.6.3_acceptance_report.md`](docs/validation/M0.6.3_acceptance_report.md)）。
  - **全栈连续在线 10 分钟**：`NOT RUN`（上述 `605.1s` 验证中途因测试 Gateway 重启触发 fail-closed 停栈）。
  - **60 分钟专项 soak 压测**：`OUT_OF_SCOPE`。
  - **UI 已知小瑕疵**：Zone C 自动巡检执行期间，侧边栏状态徽章曾停留「空闲」而后端实际为 `INSPECTING`；首包 SSE 到达前顶部短暂显示「离线」。
  - **内部技术债务**：`InspectionMissionNode` 仍内联实例化 `MissionNavigator`；长耗时服务仍为 `.srv`（已用 quick-accept + 后台工作线程缓解）；`UnifiedSITLMotionNode` 仍含短超时 `px4-listener` 轮询。完整清单见 [`docs/roadmap/current_status.md`](docs/roadmap/current_status.md)。

---

## 6. 文档导航

- **系统架构**：[`docs/architecture/overview.md`](docs/architecture/overview.md) · [`docs/architecture/package_architecture.md`](docs/architecture/package_architecture.md) · [`docs/architecture/runtime_dataflow.md`](docs/architecture/runtime_dataflow.md)
- **构建与部署**：[`docs/guides/quickstart.md`](docs/guides/quickstart.md) · [`docs/deployment/SkySentinel_Deployment_Guide.md`](docs/deployment/SkySentinel_Deployment_Guide.md)
- **开发规范**：[`AGENTS.md`](AGENTS.md) · [`docs/architecture/architecture_decisions.md`](docs/architecture/architecture_decisions.md)
- **测试说明**：[`tests/README.md`](tests/README.md) · [`CHANGELOG.md`](CHANGELOG.md)
- **接口说明**：[`docs/interfaces/ros2_interfaces.md`](docs/interfaces/ros2_interfaces.md) · [`docs/interfaces/ground_station_api.md`](docs/interfaces/ground_station_api.md)
- **验收报告**：[`docs/README.md`](docs/README.md) · [`docs/validation/evidence_index.md`](docs/validation/evidence_index.md) · [`docs/validation/L4_sitl_acceptance_report.md`](docs/validation/L4_sitl_acceptance_report.md) · [`docs/validation/GCS-4_acceptance_report.md`](docs/validation/GCS-4_acceptance_report.md) · [`docs/validation/Phase2_sitl_acceptance_report.md`](docs/validation/Phase2_sitl_acceptance_report.md)
- **依赖及复用说明**：[`dependencies/README.md`](dependencies/README.md) · [`dependencies/versions.yaml`](dependencies/versions.yaml) · [`THIRD_PARTY_LICENSES.md`](drone_ws/src/sky_sentinel_description/THIRD_PARTY_LICENSES.md)

---

## 7. 开源许可与第三方声明

- **根项目许可证**：仓库根目录当前**尚未放置 `LICENSE` 文件**；各 ROS 2 包的 `package.xml` 存在差异（6 个 `Apache-2.0`、3 个 `BSD-3-Clause`、`sky_sentinel_world` 为 `TODO`）。最终根项目许可证须由仓库所有者确认后统一添加。
- **第三方与 Underlay 许可**：复用组件的来源与版权约束详见 [`dependencies/README.md`](dependencies/README.md) 与 [`drone_ws/src/sky_sentinel_description/THIRD_PARTY_LICENSES.md`](drone_ws/src/sky_sentinel_description/THIRD_PARTY_LICENSES.md)。`UAV Simulation.tar.xz` 归档在确认再分发权利前**不得**作为公开 Release Asset 分发。
