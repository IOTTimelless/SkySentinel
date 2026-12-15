# SkySentinel M1 — 验收报告（Mode A 复用适配与 Mode B 继承盘点）

> 编制日期：2026-12-15<br>
> 工程根目录：`/data/workspace/SkySentinel`（容器内 `/workspace/SkySentinel`）<br>
> 原工程（只读，零修改）：`/data/workspace/mid360-uav-sim`<br>
> 关联审计与复用方案文档：[M1_mode_a_b_audit_and_reuse.md](M1_mode_a_b_audit_and_reuse.md)

---

## 1. 验收结论摘要

| 验收项 | 结果 | 证据来源 |
|---|---|---|
| 1. 原有 Mode A 核心算法已识别并复用（无重复实现） | **通过** | Underlay 直接运行 `fuel_input_bridge`、`waypoint_generator`、`exploration_node`（SDFMap + FrontierFinder + LKH TSP + Kinodynamic A* + B-spline）、`traj_server` |
| 2. 能利用当前 Mid-360 与 FAST-LIO2 数据 | **通过** | 实验二（真实 M0.5 SITL + FAST-LIO2）`odom=151`、`cloud_registered=151`、`sdf_map_local=565`、`max_active_frontier_clusters=6` |
| 3. 能识别未知区域和探索目标 | **通过** | 实验一 `max_active_frontier_clusters=60`（6,474 次 Frontier 更新）；实验二 `max_active_frontier_clusters=6`（200 次更新） |
| 4. 能使用原有轨迹生成算法生成探索轨迹 | **通过** | 实验一生成 **94 条 B-spline 轨迹**（`traj_id 1..94`）与 **7,541 条 `/planning/pos_cmd`**（100Hz） |
| 5. 能在不同工业区域持续更新探索目标 | **通过** | 实验一机器人与目标轨迹持续跨越 **A（起降区）-> B（主干管廊）-> F（交叉区）**，航程 `55.772 m` |
| 6. 能记录探索历史并判断终止条件 | **通过** | `exploration_supervisor` + `termination_policy` 落盘完整 JSON 历史与 `MAX_DURATION_REACHED` / `PLANNING_STALL` / `NO_FRONTIER_IDLE` / `COVERAGE_TARGET_REACHED` / `SAFETY_VIOLATION` 判定 |
| 7. 真实 Gazebo 场景下的探索实验结果 | **通过** | 实验一（纯 Gazebo 工业管廊 + Mid-360 闭环，无 PX4 控制）与实验二（真实 M0.5 静止 SITL + FAST-LIO2，零 PX4 控制）均已完成并归档 |
| 8. 地图覆盖率和探索效率评价 | **通过** | 实验一全盒覆盖 **441.5 m² / 814.0 m²（54.24%）**、3D 占据体素 **17,965 个（280.703 m³）**、效率 **5.579 m²/s** / **7.916 m²/m** |
| 9. 原有 Mode B 核心实现完整盘点与保护 | **通过** | [M1_mode_a_b_audit_and_reuse.md](M1_mode_a_b_audit_and_reuse.md) 完成全部 9 个节点、接口与 `/camera/capture` 拍照服务盘点；原工程零修改 |
| 10. 不存在未经说明的算法重复实现 | **通过** | Overlay `sky_sentinel_exploration` 仅提供参数适配、监督记录、终止判定、控制隔离与验证驱动，未重写 FUEL / Frontier / 3D A* / APF |
| 11. M0.6.3 飞行控制安全边界保持锁定 | **通过** | `enable_real_control: false`；两次实验 `/fmu/in/*` 发布者数均为 `0`；`--mode sitl_control` 返回退出码 `4` 拒绝执行 |

**验证范围声明**：本阶段已完成**软件适配、离线单元测试、真实 M0.5 静止 SITL 在线数据接入验证、以及无 PX4 运动控制的真实 Gazebo 工业管廊多区域闭环探索实验**；**动态 PX4 自主探索飞行与 M0.6.3 故障安全解除不在本阶段范围内**。

---

## 2. 新增与修改文件清单

1. **新增 ROS 2 包 `sky_sentinel_exploration`**（`/data/workspace/SkySentinel/drone_ws/src/sky_sentinel_exploration/`）：
   - `config/mode_a_tunnel.yaml`：工业管廊 40m×28m×4.5m `SDFMap`（`76m×32m×6m`, `res=0.15m`）、`WorldAnchor` 与终止策略配置。
   - `launch/mode_a_exploration.launch.py`：复用 Underlay `fuel_input_bridge`、`waypoint_generator`、`exploration_node`、`traj_server`，自动生成独立可写 `/tmp/skysentinel_lkh_tsp/single.par`（绕过原工程硬编码路径），并启动 `exploration_supervisor`（零 PX4 控制）。
   - `sky_sentinel_exploration/tunnel_zones.py`：A–H 工业区域映射、`WorldAnchor` (`camera_init <-> world`) 变换、2D/3D 覆盖率与效率评估器。
   - `sky_sentinel_exploration/termination_policy.py`：探索历史记录与 6 类确定性终止条件判定器。
   - `sky_sentinel_exploration/control_isolation.py`：`/fmu/in/*` 零发布者审计与 Mode A/B 节点互斥检查器。
   - `sky_sentinel_exploration/exploration_supervisor.py`：ROS 2 监督节点（自动触发、历史与覆盖率追踪、终止判定、JSON 报告落盘、状态发布 `/sky_sentinel/mode_a/status`）。
   - `sky_sentinel_exploration/gazebo_kinematic_driver.py`：仅用于 M1 无 PX4 运动控制的真实 Gazebo 工业管廊验证驱动（通过 `/set_entity_state` 沿 FUEL `/planning/pos_cmd` 推进真实 Mid-360 传感器）。
2. **新增独立启动入口**：
   - `scripts/m1_mode_a_start.py`、`scripts/m1_mode_a_start.sh`：支持 `observe_sitl`、`gazebo_kinematic` 与 fail-closed 阻断的 `sitl_control`；含冲突进程检查与 PID 进程组安全清理。
3. **新增自动化测试**：
   - `tests/m1/test_mode_a_integration.py`（12 项测试）。
4. **新增文档与实验报告**：
   - `docs/validation/M1_mode_a_b_audit_and_reuse.md`
   - `docs/validation/M1_acceptance_report.md`
   - 归档：[Gazebo 运动学](m1/m1_gazebo_kinematic_report.json)、[SITL 静止观测](m1/m1_observe_sitl_report.json)。以下命令保留当时的输出路径。

---

## 3. 真实 Gazebo 场景探索实验结果

### 3.1 实验一：真实 Gazebo 工业管廊 + Mid-360 + 原有 Mode A FUEL 多区域闭环（无 PX4 控制）

- **执行命令**：
  ```bash
  /workspace/SkySentinel/scripts/m1_mode_a_start.sh \
    --mode gazebo_kinematic --duration-s 75 \
    --report-path /workspace/SkySentinel/reports/m1_gazebo_kinematic_report.json
  ```
- **关键数据**（来源：`docs/validation/m1/m1_gazebo_kinematic_report.json`）：
  - 终止原因：`MAX_DURATION_REACHED`（`elapsed=75.2s >= 75.0s`）
  - 数据流计数：`odom=1586`、`cloud_registered=792`、`sdf_map_local=1501`、`bspline=94`、`pos_cmd=7541`
  - Frontier 识别：最大活跃簇数 **`60`**，累计记录 **`6,474`** 次 Frontier 快照
  - 轨迹更新示例：
    - 第 1 条轨迹（`t=4.19s`）：A 区 `[4.04, 14.05, 1.43]` -> A 区 `[2.79, 12.66, 2.10]`（位移 `1.98 m`，11 个控制点）
    - 第 94 条轨迹（`t=79.12s`）：F 区 `[21.41, 11.23, 0.66]` -> B 区 `[22.55, 13.70, 1.02]`（位移 `2.74 m`，11 个控制点）
  - 区域推进时间线：`INIT -> A (0.06s) -> B (39.34s) -> F (56.29s) -> B (70.62s) -> F (74.13s)`
  - 总航程：**`55.772 m`**
  - 覆盖与效率：
    - 2D 覆盖面积：**`441.5 m² / 814.0 m²`（54.24%）**
    - 3D 占据体素：**`17,965` 个（`280.703 m³`）**
    - 探索效率：**`5.5793 m²/s`**、**`7.9162 m²/m`**
  - 分区域覆盖率：A 区 **100.0%**、F 区 **100.0%**、C 区 **97.77%**、B 区 **91.83%**、D 区 **88.49%**、H 区 **71.88%**、E 区 **44.05%**、G 区 **12.86%**
  - 控制隔离审计：`isolation_ok: true`（`/fmu/in/*` 发布者均为 `0`，冲突节点为 `[]`）

### 3.2 实验二：真实 M0.5 静止 SITL（Mid-360 + FAST-LIO2 + PX4 只读）+ Mode A 在线接入

- **执行命令**：先启动 `/workspace/SkySentinel/scripts/m0_5_start.sh`，待 FAST-LIO2 就绪后执行：
  ```bash
  /workspace/SkySentinel/scripts/m1_mode_a_start.sh \
    --mode observe_sitl --duration-s 25 \
    --report-path /workspace/SkySentinel/reports/m1_observe_sitl_report.json
  ```
- **关键数据**（来源：`docs/validation/m1/m1_observe_sitl_report.json`）：
  - 数据流计数：`odom=151`、`cloud_registered=151`、`sdf_map_local=565`
  - Frontier 识别：在静止起降台即识别到 **`6`** 个活跃 Frontier 簇（200 次快照），扫描覆盖 A 区 **100.0%**、B 区前段 **64.42%**、F 区入口 **44.17%**（总计 `131.25 m²`，`2,343` 个 3D 占据体素）
  - 地面安全边界确认：静止于地面 `z_world ≈ 0.049 m` 时低于探索盒下界 `box_min_z=0.4 m` 且处于地面膨胀区，因此 `bspline=0`（符合预期——正式飞行必须先起飞至悬停高度如 `1.45 m` 再触发 FUEL）
  - 控制隔离审计：`isolation_ok: true`（`/fmu/in/*` 发布者均为 `0`），实验结束通过 `m0_5_stop.sh` 干净清理全部进程

---

## 4. 开发与验证过程中实际发现并修复的问题

1. **Underlay `lkh_tsp_solver` 段错误（SIGSEGV）**：
   - **根因**：原工程 `install/lkh_tsp_solver/share/lkh_tsp_solver/resource/single.par` 硬编码路径 `/home/sim/drone_ws/...`，在 `skysentinel-dev` 容器内不存在，导致 `solveTSPLKH` 打开文件失败并在 `__fprintf_chk` 触发空指针段错误（`0xc0`）。
   - **修复**：零修改原工程，在 `mode_a_exploration.launch.py` 的 `_prepare_tsp_dir()` 中动态创建 SkySentinel 自有 `/tmp/skysentinel_lkh_tsp/single.par` 并传给 `exploration.tsp_dir`。
2. **`m1_mode_a_start.sh` `set -u` 与 ROS 2 `setup.bash` 冲突**：`COLCON_TRACE` 未定义报错，已改为 `source env.sh` 后再启用 `set -u`。
3. **`spawn_entity.py` `lxml` 解析 XML 声明报错**：临时渲染 SDF 改为 `xml_declaration=False`。
4. **航程跳变保护边界值**：`tunnel_zones.py` 中 `step < 5.0` 误滤 `5.0 m` 步长，已修复为 `step <= 5.0`。

---

## 5. 编译与自动化测试结果

- **增量编译**：`/workspace/SkySentinel/scripts/build.sh --packages-select sky_sentinel_exploration` -> **通过**（`0.87s`）
- **M1 新增单元测试**：`python3 -m unittest discover -s /workspace/SkySentinel/tests/m1 -v` -> **12 / 12 通过**
- **M0.6.2 回归测试**：`python3 -m unittest discover -s /workspace/SkySentinel/tests/m062 -v` -> **27 / 27 通过**
- **原工程完整性**：`/data/workspace/mid360-uav-sim` 零修改。

---

## 6. 遗留风险与后续建议（M2 / M0.6.3）

1. **M0.6.3 运动阶段故障安全限制保持有效**：本阶段未启用 PX4 运动控制，后续将 Mode A `/planning/pos_cmd` 接入 M0.6.2 `SafetyGuard` + `PX4ControlAdapter` 前仍需完成对应专项审查与起飞高度衔接。
2. **Mode A -> Mode B 地图交接（M2）**：需在 Mode A 探索期间挂接只读 `octomap_server` 并导出 `.bt` 先验地图供 Mode B 加载。
3. **Mode B 六层地图与多目标巡检（M2/M3）**：需核验 `octomap_height_layer_server` Rule 3 未知格降级策略、补充目标偏航对准与空中多航点续飞生命周期，并保留 `/camera/capture` 服务供 M4–M6 巡检继承。
