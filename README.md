# SkySentinel — 自主工业巡检无人机仿真系统

SkySentinel 是一套基于 **ROS 2 Humble、Gazebo Classic 11、PX4 SITL、Livox Mid-360 与 FAST-LIO2** 构建的工业管廊无人机自主巡检软件系统（Overlay 工程），复用只读 Underlay 中的成熟探索与三维规划算法，聚焦**地图治理、路径仲裁、统一安全运动控制、工业设备视觉感知、多目标巡检任务编排与结构化报告生成**。

> **验证边界声明**：本仓库严格区分 **Gazebo Kinematic 回归仿真**、**PX4 `OBSERVE_ONLY` 只读遥测** 与 **PX4 `SITL_CONTROL` 物理闭环仿真**。所有 `PASS` 结论均仅适用于已归档的受控仿真配置；项目**未进行、也不声称物理真机实飞验收**，`enable_real_control` 默认且在仓库配置中强制保持 `false`。

---

## 1. 核心能力与最终效果

- **科幻工业管廊与独立设备资产**：含 6 类工业巡检目标（阀门、压力表、配电柜、指示灯等）及其正常/异常可切换状态，模块化 URDF/Xacro 无人机描述与独立 Gazebo 模型库。
- **传感器与定位真值体系**：Livox Mid-360 + IMU + 相机仿真接入，FAST-LIO2 室内建图定位与 50 Hz 仿真时间 Ground Truth 插件（GT 严格仅用于离线评测与可视化，绝不参与控制或感知推理）。
- **自主探索与三维避障导航**：通过 Underlay 复用 Mode A（FUEL / Frontier / LKH TSP / Kinodynamic A* / B-spline）与 Mode B（OctoMap / 分层 3D 全局规划 / APF），叠加版本化三态地图快照、路径净空校验、过期路径拦截与动态障碍绕行重规划。
- **统一安全运动执行层**：以 `sky_sentinel_msgs` 类型化服务（`ExecutePath`、`MotionCommand`）和 `MotionStatus` 统一 `KINEMATIC`、`OBSERVE_ONLY` 与门控 `SITL_CONTROL` 后端，保持唯一运动控制源与 fail-closed 安全预检。
- **工业设备视觉感知与多目标巡检**：相机质量门禁、多类设备检测与状态/读数/异常识别（含 `UNKNOWN` 拒识）、多目标优先级调度、观察位姿/偏航对准、失败重试、断点恢复、自主返航与 JSON/Markdown/HTML 巡检报告生成。

---

## 2. 当前 ROS 2 软件架构

详细设计见唯一总体架构入口：[`docs/architecture/overview.md`](docs/architecture/overview.md)，正式接口契约见 [`docs/interfaces/ros2_interfaces.md`](docs/interfaces/ros2_interfaces.md)。

```mermaid
flowchart TB
  subgraph SIM["仿真与飞控底座（Underlay 只读复用）"]
    GZ["Gazebo Classic 11\n工业管廊世界 + Mid-360 / IMU / Camera"]
    PX4["PX4 SITL v1.14.3 + Micro XRCE-DDS"]
    ALG["Underlay 算法\nFAST-LIO2 · Mode A (FUEL) · Mode B (OctoMap / Layered Planner / APF)"]
  end

  subgraph OVERLAY["SkySentinel Overlay（10 个正式 ROS 2 Package）"]
    DESC["sky_sentinel_description\nURDF/Xacro & TF"]
    WORLD["sky_sentinel_world\n世界与独立设备模型"]
    GT["sky_sentinel_gt_plugin\n50 Hz 仿真真值（仅评估）"]
    MAP["sky_sentinel_mapping\n世界锚定 / 三态体素 / 地图快照"]
    EXP["sky_sentinel_exploration\nMode A 探索监督与终止"]
    NAV["sky_sentinel_navigation\n分层规划适配 / 路径仲裁 / 重规划"]
    PERC["sky_sentinel_perception\n图像质量门禁 / 设备识别 / 异常诊断"]
    MISS["sky_sentinel_mission\n多目标巡检调度 / 生命周期 / 报告"]
    MOT["sky_sentinel_motion\n统一运动后端 (KINEMATIC / OBSERVE_ONLY / SITL) & SafetyGuard"]
    MSGS["sky_sentinel_msgs\n类型化 ROS 2 Msg / Srv 契约"]
  end

  GZ --> ALG
  DESC --> GZ
  WORLD --> GZ
  GZ --> GT
  ALG --> MAP
  MAP --> EXP
  MAP --> NAV
  EXP --> NAV
  GZ --> PERC
  PERC --> MISS
  NAV --> MISS
  MISS -->|"ExecutePath / MotionCommand (sky_sentinel_msgs)"| MOT
  MOT -->|"唯一运动控制源"| PX4
  MOT -.->|"KINEMATIC 回归模式"| GZ
  PX4 <--> GZ
```

**控制权与边界**：
- **Mission** 只负责巡检目标排序、单设备生命周期、异常处理与报告汇总，不直接发布 `/planning/pos_cmd` 或触碰 PX4。
- **Navigation** 负责路径规划、净空校验、版本仲裁与动态重规划。
- **Motion** 是唯一运动执行与安全守卫拥有者；`KINEMATIC` 用于快速回归，`OBSERVE_ONLY` 零控制发布，`SITL_CONTROL` 必须通过实例校验与安全门禁。
- **Ground Truth** 严格隔离，仅用于离线误差统计与可视化。

---

## 3. 10 个正式 ROS 2 Package 职责

| Package | 核心职责 | 说明 / 边界 |
|---|---|---|
| `sky_sentinel_description` | 无人机 URDF/Xacro、传感器外参权威定义与 `robot_state_publisher` | 统一外参来源，消除多处漂移 |
| `sky_sentinel_world` | 科幻工业管廊 Gazebo World、6 类独立工业设备模型与资产配置 | 提供可切换正常/异常场景模型 |
| `sky_sentinel_gt_plugin` | 50 Hz Gazebo 仿真时间 Ground Truth C++ 插件 | 仅用于离线评测与可视化，不接入控制/感知 |
| `sky_sentinel_msgs` | 正式 ROS 2 类型化消息与服务契约（Motion / Mission / Perception） | `MotionStatus`、`ExecutePath`、`MotionCommand`、`InspectDevice` 等 |
| `sky_sentinel_mapping` | 一次性 `WorldAnchor`、三态体素地图、EDT 净空、版本化地图快照与坐标变换 | 保持 `UNKNOWN/FREE/OCCUPIED` 语义 |
| `sky_sentinel_exploration` | Mode A（FUEL）探索监督、覆盖率统计与终止判定 | 复用 Underlay FUEL，不重复实现探索算法 |
| `sky_sentinel_navigation` | 分层全局规划适配、扫掠球体净空复核、路径版本仲裁、局部恢复与重规划 | 复用 Underlay `LayeredGlobalPlanner` / APF |
| `sky_sentinel_motion` | 统一运动执行（`GazeboKinematicDriver` / `UnifiedSITLMotionNode`）、PX4 适配、健康监测与 `SafetyGuard` | 唯一控制源，默认 `enable_real_control=false` |
| `sky_sentinel_perception` | 相机接入、图像质量评估、工业设备检测、专有状态/读数识别与异常诊断 | 零 Ground Truth 推理依赖 |
| `sky_sentinel_mission` | 多目标巡检调度、单设备生命周期状态机、观察对准、断点恢复、报告生成与统一系统 Launch | 通过 `sky_sentinel_msgs` 调用 Motion |

---

## 4. 核心技术栈

- **中间件与语言**：ROS 2 Humble、Python 3.10、C++17（Gazebo 插件 / CMake / `colcon`）
- **仿真与飞控**：Gazebo Classic 11、PX4 SITL `v1.14.3`、Micro XRCE-DDS Agent
- **感知与定位**：Livox Mid-360 仿真激光雷达、IMU、单目相机、FAST-LIO2、OpenCV
- **规划与探索（Underlay 只读复用）**：Mode A（FUEL、SDFMap、FrontierFinder、LKH TSP、Kinodynamic A*、B-spline）与 Mode B（OctoMap、分层 3D 全局规划、APF）
- **工程保障**：GitHub Actions（语法检查、架构边界/配置/安全门禁/文档链接校验、14 个纯 Python 单元测试套）与容器内 152 项全量自动化测试

---

## 5. 阶段成果与验证状态（M0–M6 & Phase 2）

| 阶段 | 核心交付内容 | 验证模式 | 当前状态 | 验收报告与证据 |
|---|---|---|---|---|
| **M0.1–M0.5** | 工业管廊场景、6 类工业设备、传感器接入、PX4 SITL + FAST-LIO2 静态联调 | Gazebo / PX4 SITL (Static) | **PASS** | [`M0.5_acceptance_report.md`](docs/validation/M0.5_acceptance_report.md) |
| **M0.6.1-R1/R2** | 50 Hz GT 插件、坐标变换审查、FAST-LIO2 Z 轴偏差根因修复（-0.0878m → -0.0056m）、PX4 预检 | Gazebo / PX4 SITL (Static) | **PASS** | [`M0.6.1-R2_alignment_results.md`](docs/validation/M0.6.1-R2_alignment_results.md) |
| **M0.6.2** | 受控运动状态机、PX4 适配器、健康监测与 fail-closed `SafetyGuard` | Mock / Observe-Only | **PASS** | [`M0.6.2_acceptance_report.md`](docs/validation/M0.6.2_acceptance_report.md) |
| **M0.6.3** | A 区受控飞行起降/悬停/平移/返回及首阶段失效保护测试 | PX4 SITL | **正常流程 PASS / 历史整体 BLOCKED**（移动故障项后续在 Phase 2 补齐） | [`M0.6.3_acceptance_report.md`](docs/validation/M0.6.3_acceptance_report.md) |
| **M1** | Underlay Mode A（FUEL）工业管廊探索复用适配与 Mode B 源码盘点 | Gazebo Kinematic + SITL Observe | **PASS** | [`M1_acceptance_report.md`](docs/validation/M1_acceptance_report.md) |
| **M2 / M2-R1 / M2-Final** | OctoMap 地图交接、三态体素净空、分层 3D 规划、APF 避障与有界恢复 | Gazebo Kinematic | **PASS** | [`M2_Final_acceptance_report.md`](docs/validation/M2_Final_acceptance_report.md) |
| **M3** | 探索 → 地图交接 → 多目标导航 → 动态障碍撤销重规划闭环 | Gazebo Kinematic | **PASS** | [`M3_acceptance_report.md`](docs/validation/M3_acceptance_report.md) |
| **M4** | `sky_sentinel_perception` 视觉感知：66 在线样本 + 24 退化样本，检测/异常 Macro F1 = `1.0000`，均值 `26.09 ms` | Gazebo Camera Live | **PASS** | [`M4_acceptance_report.md`](docs/validation/M4_acceptance_report.md) |
| **M5** | `sky_sentinel_mission` 多设备调度、8 类异常单测、7 目标连续巡检 + 自主返航（`62.80 s`） | Gazebo Kinematic + Live Camera | **PASS** | [`M5_acceptance_report.md`](docs/validation/M5_acceptance_report.md) |
| **M6** | 10 包架构归位、独立模型库、统一 Launch 与系统集成回归 | Gazebo Kinematic + Clean Build | **PASS**（预建管廊航路模式；RViz 录屏 `NOT RUN`） | [`M6_final_acceptance_report.md`](docs/validation/M6_final_acceptance_report.md) |
| **Phase 2** | 统一运动契约、5 目标真实 PX4 SITL 巡检与返航上锁（`487.70 s`，FAST-LIO2 3D RMSE `0.0480 m`）+ 3 项移动故障保护（取消/EV 断流/重复控制源） | **PX4 SITL** | **核心闭环 PASS**；Mode A+SITL 同轮在线探索 `NOT RUN`；RViz 录屏 `NOT RUN` | [`Phase2_sitl_acceptance_report.md`](docs/validation/Phase2_sitl_acceptance_report.md) |
| **工程治理与回归** | 10 包构建、L0/L1（33 文件 / 189 用例）/L2（43 用例）/C++ gtest（6/6）、P3 文档整合与资产治理 | `skysentinel-dev` + CI | **PASS** | [`current_status.md`](docs/roadmap/current_status.md) · [`evidence_index.md`](docs/validation/evidence_index.md) |
| **GCS-3** | 浏览器实时监控、T2→T1 KINEMATIC 巡检、异常识别、人工复核、媒体与报告归档 | Gazebo KINEMATIC | **PASS（KINEMATIC）** | [`GCS-3_R3_final_validation.md`](docs/validation/GCS-3_R3_final_validation.md) |
| **GCS-4** | 统一 profile 生命周期、系统稳定性、恢复矩阵、演示证据与 Mode A 干净退出 | Gazebo KINEMATIC | **PASS（KINEMATIC）** | [`GCS-4_acceptance_report.md`](docs/validation/GCS-4_acceptance_report.md) |

---

## 6. 真实运行效果与演示证据

| 工业管廊 Gazebo 仿真场景 | Mid-360 / FAST-LIO2 RViz 视图 |
|---|---|
| ![Gazebo 工业管廊场景](docs/development/images/m05-acceptance-gazebo.png) | ![RViz 点云与定位视图](docs/development/images/m05-acceptance-rviz.png) |

| 阀门异常视觉样例（T2） | 压力表超压异常样例（T4） |
|---|---|
| ![T2 阀门异常](docs/development/images/m03-T2-anomaly.jpg) | ![T4 压力表超压](docs/development/images/m03-T4-anomaly.jpg) |

- **Phase 2 真实 PX4 SITL 5 目标巡检结构化报告**：[Markdown 报告](docs/validation/phase2/skysentinel_phase2_sitl_inspection_01_inspection_report.md) · [HTML 报告](docs/validation/phase2/skysentinel_phase2_sitl_inspection_01_inspection_report.html) · [JSON 报告](docs/validation/phase2/skysentinel_phase2_sitl_inspection_01_inspection_report.json) · [遥测精度汇总](docs/validation/phase2/sitl_inspection_03_telemetry_summary.json)
- **M5 Gazebo 7 目标连续巡检报告**：[Markdown 报告](docs/validation/m5/skysentinel_industrial_inspection_01_inspection_report.md) · [HTML 报告](docs/validation/m5/skysentinel_industrial_inspection_01_inspection_report.html)
- **历史导航与探索回放录像（Kinematic）**：[M2-Final 规划录像](docs/validation/m2final/demo2/rviz.mp4) · [M3 探索到导航录像](docs/validation/m3/rviz.mp4)

---

## 7. 构建、启动与测试

本仓库依赖已构建的 ROS 2 Humble Underlay（默认容器路径 `/workspace/mid360-uav-sim`，可通过环境变量指定）。完整步骤与故障排查见 [`docs/guides/quickstart.md`](docs/guides/quickstart.md)。

### 构建与环境加载

```bash
export SKY_SENTINEL_UNDERLAY_ROOT=/workspace/mid360-uav-sim
./scripts/build.sh
source ./scripts/env.sh
ros2 pkg list | grep '^sky_sentinel_'
```

### 构建与完整 KINEMATIC 运行入口

```bash
# 完整 Zone C 运行需在已核验的 skysentinel-dev 容器中执行
docker exec -it -w /workspace/SkySentinel \
  -e SKY_SENTINEL_UNDERLAY_ROOT=/workspace/mid360-uav-sim \
  skysentinel-dev bash -lc '
    ./scripts/skysentinel.sh preflight --profile zone_c_inspection && \
    ./scripts/skysentinel.sh start --profile zone_c_inspection'

# 查看状态并停止由该入口创建的实例
docker exec -it -w /workspace/SkySentinel skysentinel-dev ./scripts/skysentinel.sh status
docker exec -it -w /workspace/SkySentinel skysentinel-dev ./scripts/skysentinel.sh stop

# 仅启动已有业务组合 Launch。它不负责 Gazebo、Mapping、Navigation 或 Gateway 的完整编排
SKY_SENTINEL_MOTION_BACKEND=kinematic ./scripts/bringup.sh

# 2. PX4 只读观察模式（零 /fmu/in/* 控制发布者）
SKY_SENTINEL_MOTION_BACKEND=observe_only ./scripts/bringup.sh

# 3. PX4 SITL 受控模式（必须提供已核验的隔离 SITL 工作目录，缺失时 fail-closed）
SKY_SENTINEL_MOTION_BACKEND=sitl_control ./scripts/bringup.sh px4_workdir:=/path/to/px4-instance
```

### Web 地面站

[本地启动和操作](apps/ground_station/README.md) · [地面站 REST/SSE 接口](docs/interfaces/ground_station_api.md) · [GCS-3 验收结果](docs/validation/GCS-3_R3_final_validation.md)

GCS-4 在 `KINEMATIC` 边界内已为 **`PASS`**。统一 profile 生命周期入口、真实 KINEMATIC 运行状态、Zone A 探索与地图交接、Zone C 连续巡检、独立源断流恢复、Gateway 重启后的历史档案恢复、原子媒体写入保护、真实 `EROFS` 写入失败验证、3600 秒综合移动负载、Zone A/Zone C 连续浏览器演示以及 Mode A 全部 5 节点干净退出均已具备证据，详见 [GCS-4 验收报告](docs/validation/GCS-4_acceptance_report.md)。PX4 SITL、ARM、Offboard 与真机飞行仍在 `OUT_OF_SCOPE` 边界外。

### 静态检查与自动化测试

分层测试入口（L0–L4）与覆盖说明见 [`tests/README.md`](tests/README.md)：

```bash
# 统一分层测试入口（all-ci = L0 + L1，无 ROS 依赖）
./scripts/run_tests.sh --tier all-ci
./scripts/run_tests.sh --tier L0|L1|L2|L3|L4

# 或单独运行静态检查 / 容器内 ROS 2 回归
python3 -m compileall -q drone_ws/src scripts tests
python3 scripts/check_engineering_consistency.py
bash -c 'shopt -s globstar nullglob; bash -n scripts/*.sh scripts/**/*.sh'
source ./scripts/env.sh && pytest -q tests/
```

---

## 8. 当前未解决的问题与已知限制

1. **Mode A（FUEL）+ PX4 SITL 同轮在线探索联飞（`NOT RUN`）**：`UnifiedSITLMotionNode` 已实现受控 `ENABLE_EXTERNAL_TRAJ` 门控接口，但 Phase 2 5 目标真实 PX4 SITL 巡检采用经 SDF 净空验证的预建管廊航路，尚未在同一次 PX4 SITL 飞行中联跑全廊 Mode A 在线探索。
2. **连续不剪辑 RViz2 GUI 演示录像（`NOT RUN`）**：当前开发容器 `skysentinel-dev` 无 X11 桌面显示，需在带显示器的桌面环境录制。
3. **无预构建 Underlay 的全新宿主机复现（`NOT RUN`）**：Underlay 仍为外部只读归档（非 Git 仓库）；环境版本、Overlay 依赖与 3 个已授权退出补丁统一记录在 [`dependencies/README.md`](dependencies/README.md) 与 [`dependencies/versions.yaml`](dependencies/versions.yaml)。
4. **GCS-4 已在 `KINEMATIC` 边界内关闭为 `PASS`**：统一 profile 入口、三轮生命周期、Zone A 探索与地图交接、三轮 Zone C 巡检、健康恢复、3600 秒综合移动负载、fresh checkout 运行、Zone A/Zone C 连续浏览器录像、真实 `EROFS` 归档写入失败验证以及授权后的 Mode A 退出修复（5 节点均以 `0` 退出）均已完成验收，详见 [GCS-4 验收报告](docs/validation/GCS-4_acceptance_report.md)。PX4 SITL、ARM、Offboard 与真机飞行仍属 `OUT_OF_SCOPE`。
5. **内部技术债务**：`UnifiedSITLMotionNode` 仍通过短超时 `px4-listener` 子进程轮询 `vehicle_command_ack` / `vehicle_land_detected`，后续可进一步迁至纯 ROS 2 uORB 订阅；详细追踪见 [`docs/roadmap/current_status.md`](docs/roadmap/current_status.md)。

---

## 9. 文档导航与许可说明

- **文档总入口**：[`docs/README.md`](docs/README.md)
- **当前架构**：[`docs/architecture/overview.md`](docs/architecture/overview.md)
- **ROS 2 接口契约**：[`docs/interfaces/ros2_interfaces.md`](docs/interfaces/ros2_interfaces.md)
- **开发规范**：[`AGENTS.md`](AGENTS.md) · **变更记录**：[`CHANGELOG.md`](CHANGELOG.md)
- **第三方许可**：见 [`drone_ws/src/sky_sentinel_description/THIRD_PARTY_LICENSES.md`](drone_ws/src/sky_sentinel_description/THIRD_PARTY_LICENSES.md)。根项目 `LICENSE` 保留由仓库所有者确认后添加。
