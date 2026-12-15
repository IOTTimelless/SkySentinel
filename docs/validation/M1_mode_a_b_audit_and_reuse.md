# SkySentinel M1 — Mode A / Mode B 源码审计、复用方案与 Mode B 继承接口

> 编制日期：2026-12-15<br>
> 审计对象：`/data/workspace/mid360-uav-sim`（只读，未修改原工程任何文件）<br>
> 目标工程：`/data/workspace/SkySentinel`（独立 Git 仓库，通过 Underlay 复用原工程已编译包）

---

## 1. 仓库基线与许可证核查

| 子仓 / 包 | 路径 | Git Commit / 分支 | 本地定制状态 | 许可证 |
|---|---|---|---|---|
| `FUEL` | `mid360-uav-sim/drone_ws/src/FUEL` | `64384d9f` (`main`, `SheepYang666/FUEL-ROS2`) | 14 个已修改文件 + `algorithm_mode_a.launch.py` | 根仓 **GNU GPLv3**；`fuel_ros2_compat`/`so3_control`/`quadrotor_msgs` 为 **BSD**；`rviz_plugins` 为 **LGPLv3** |
| `FAST_LIO` | `mid360-uav-sim/drone_ws/src/FAST_LIO` | `2fffc570` (`ros2`, `Ericsii/FAST_LIO_ROS2`) | `M config/mid360.yaml` | 根仓 **GNU GPLv2**（`package.xml` 标注 BSD） |
| `px4_msgs` | `mid360-uav-sim/drone_ws/src/px4_msgs` | `ffb6e80` (`v1.14.0`) | 干净 | **BSD 3-Clause** |
| `PX4-Autopilot` | `mid360-uav-sim/PX4-Autopilot` | `1dacb4cd` (`v1.14.3`) | 定制机型 `10020_gazebo-classic_iris_mid360` | **BSD 3-Clause** |
| `my_mission` / `lio_px4_bridge` / `octomap_height_layer_server` | `mid360-uav-sim/drone_ws/src/*` | 非独立 Git 仓 | 原工程自有 ROS 2 包 | `TODO: License declaration` |

**复用策略**：在 `skysentinel-dev` 容器内通过 `source /workspace/SkySentinel/scripts/env.sh` 链式加载 `/workspace/mid360-uav-sim/drone_ws/install/setup.bash`（Underlay，含 30 个已编译包）与 `/workspace/SkySentinel/drone_ws/install/local_setup.bash`（Overlay）。**未整体复制 `drone_ws`，未修改原工程任何文件**。

---

## 2. Mode A（未知环境自主探索）完整审计

### 2.1 源码位置、核心类与函数

| 模块 | 真实文件路径 | 核心类与关键函数（行号） | 职责 |
|---|---|---|---|
| 输入位姿桥接 | `my_mission/my_mission/fuel_input_bridge.py` | `FuelInputBridge` (`L11-93`) | 订阅 `/Odometry`（`camera_init`），沿机体系 `+0.14m` 偏置发布 `/fuel/map_pose`（保留原时间戳与 `frame_id`） |
| 触发器 | `FUEL/uav_simulator/Utils/waypoint_generator/src/waypoint_generator.cpp` | `goal_callback` (`L87`) | 将 `/move_base_simple/goal` 转为 `/waypoint_generator/waypoints` 触发 FUEL FSM |
| 地图与 ESDF | `FUEL/fuel_planner/plan_env/src/map_ros.cpp`<br>`FUEL/fuel_planner/plan_env/src/sdf_map.cpp` | `MapROS::cloudPoseCallback` (`L160-178`)<br>`MapROS::updateESDFCallback` (`L109-123`)<br>`SDFMap::inputPointCloud` (`L269-355`)<br>`SDFMap::updateESDF3d` (`L162-251`) | `ApproximateTime(100)` 同步 `/cloud_registered` 与 `/fuel/map_pose`，raycast 更新 logit 占据栅格与 3D ESDF（`optimistic=False` 时未知区视作障碍） |
| Frontier 提取 | `FUEL/fuel_planner/active_perception/src/frontier_finder.cpp` | `FrontierFinder::searchFrontiers` (`L55-127`)<br>`expandFrontier` (`L129-170`)<br>`sampleViewpoints` (`L668-741`)<br>`countVisibleCells` (`L779-803`) | 26 邻域 BFS 聚类 + PCA 水平二分；Mode A 已启用 `frontier.use_360_lidar=True` 适配 Mid-360 全向视场 |
| 全局探索与目标选择 | `FUEL/fuel_planner/exploration_manager/src/fast_exploration_manager.cpp` | `planExploreMotion` (`L88-335`)<br>`findGlobalTour` (`L369-469`, LKH TSP)<br>`refineLocalTour` (`L471-545`, DAG Dijkstra) | 结合 LKH ATSP 全局访问序与局部视点 DAG 精炼选择下一个 `(next_pos, next_yaw)` |
| 探索状态机 | `FUEL/fuel_planner/exploration_manager/src/fast_exploration_fsm.cpp` | `FastExplorationFSM` (`L55-376`)<br>`FSMCallback` / `safetyCallback` (`L366-376`) | 状态：`INIT -> WAIT_TRIGGER -> PLAN_TRAJ <-> PUB_TRAJ -> EXEC_TRAJ -> FINISH`；20Hz 碰撞与边界校验 |
| Kinodynamic A* | `FUEL/fuel_planner/path_searching/src/kinodynamic_astar.cpp` | `search` (`L15-181`)<br>`computeShotTraj` (`L331-394`)<br>`getSamples` (`L543-634`) | 在 `SDFMap` 安全边界内做常加速度动力学搜索并输出时间采样控制点 |
| B-spline 优化 | `FUEL/fuel_planner/bspline_opt/src/bspline_optimizer.cpp`<br>`FUEL/fuel_planner/plan_manage/src/planner_manager.cpp` | `BsplineOptimizer::optimize` (`L170-258`)<br>`FastPlannerManager::kinodynamicReplan` (`L203-288`)<br>`planYawExplore` (`L980-1071`) | NLopt 平滑/避障/可行性/最短时间优化 + `dt=0.02s` 全轨迹 `FREE` 硬校验 + 独立航向 B-spline |
| 轨迹伺服 | `FUEL/fuel_planner/plan_manage/src/traj_server.cpp` | `cmdCallback` (`L288-459`)<br>`holdLatestOdom` (`L299-344`) | 100Hz 对 `/planning/bspline` 求值并发布 `/planning/pos_cmd`（`quadrotor_msgs/PositionCommand`）；重规划空窗锁存当前 `/Odometry` |
| 原 PX4 耦合控制（**M1 隔离不启动**） | `my_mission/my_mission/fuel_pos_cmd_to_px4.py`<br>`my_mission/my_mission/mode_a_offboard_mission.py` | `FuelPosCmdToPx4` / `ModeAOffboardMission` | 发布 `/fmu/in/offboard_control_mode`、`/fmu/in/trajectory_setpoint`、`/fmu/in/vehicle_command`；缺乏 M0.6.2 SafetyGuard 与 M0.6.3 故障门禁 |

### 2.2 Mode A 数据流与接口

```text
Mid-360 (/livox/lidar, /livox/lidar/pointcloud) + IMU (/drone/imu/data)
  -> FAST-LIO2 (fastlio_mapping)
     ├── /Odometry (nav_msgs/Odometry, frame_id=camera_init, child=body)
     └── /cloud_registered (sensor_msgs/PointCloud2, frame_id=camera_init)
  -> fuel_input_bridge (+0.14m Z offset in body frame)
     └── /fuel/map_pose (geometry_msgs/PoseStamped, frame_id=camera_init)
  -> exploration_node (SDFMap -> FrontierFinder -> LKH TSP -> Kinodynamic A* -> B-spline)
     ├── /planning/bspline (bspline/Bspline)
     ├── /planning/replan, /planning/new (std_msgs/Empty)
     ├── /planning_vis/frontier, /planning_vis/viewpoints, /planning_vis/trajectory (Marker)
     └── /sdf_map/occupancy_local, /sdf_map/occupancy_local_inflate (PointCloud2)
  -> traj_server (100 Hz)
     └── /planning/pos_cmd (quadrotor_msgs/PositionCommand)
  -> [M1 安全边界] exploration_supervisor (记录历史、覆盖率、终止判定、控制隔离审计；零 /fmu/in/* 发布)
```

### 2.3 已实现 vs 尚未实现能力

- **已实现**：Mid-360 360° 视场 Frontier 提取、LKH TSP 全局排序、Kinodynamic A*、NLopt B-spline 轨迹优化、全轨迹 `FREE` 硬校验、`traj_server` 100Hz 求值与重规划锁存。
- **尚未实现（由 M1 Overlay 补齐）**：
  1. 原默认 `SDFMap` 仅 `20m x 20m x 6m`（`box [-10,10]`），无法覆盖 SkySentinel 40m×28m×4.5m 工业管廊；
  2. 无全局探索历史记录、工业区域（A–H）访问时间线、覆盖率与探索效率统计；
  3. 仅靠 `NO_FRONTIER -> FINISH`，规划失败（`FAIL`）会无限重试，缺少确定性终止策略（覆盖率达标、无前沿空闲超时、规划停滞、最大时长、安全违规）；
  4. 缺少与 Mode B 的进程互斥及 `enable_real_control: false` 强制隔离审计；
  5. `fuel_ros2_compat` 中 `ros::Time::now()` 与 `create_wall_timer` 未完全绑定节点仿真时钟（已在 M1 监督器中以独立墙钟+仿真钟双基准记录规避）。

---

## 3. Mode B（已知地图目标导航）完整审计与 M2/M3/M4–M6 继承接口

### 3.1 历史节点与文件核实

| 历史线索 | 核实结果 | 真实路径与关键函数 | M2–M6 继承决策 |
|---|---|---|---|
| `/laser_mapping` | **存在且运行** | `FAST_LIO/src/laserMapping.cpp` (`LaserMappingNode`, `L809-1172`) | **直接复用**（公共底座，沿用 SkySentinel `0.2m` 室内配置） |
| `/lio_px4_bridge` | **存在且运行** | `lio_px4_bridge/lio_px4_bridge/lio_px4_bridge.py` (`LioPx4Bridge`, `L96-306`) | **直接复用**（公共底座） |
| `/octomap_server` | **存在（apt 包 `2.3.1`）** | `ros-humble-octomap-server` (`octomap_server_node`) | **直接复用**；M2 需补充先验 `.bt`/`.ot` 地图加载路径 |
| `/octomap_height_layer_server` | **存在且运行** | `octomap_height_layer_server/src/octomap_height_layer_server.cpp` (`L17-308`, `publish_layers_if_ready` `L152-286`) | **小幅适配**（核验 Rule 3 未知格降级为 FREE 的安全风险及 `[0.80, 2.45]m` 高度范围） |
| `/layered_global_planner` | **存在且运行** | `my_mission/my_mission/layered_global_planner.py` (`LayeredGlobalPlanner`, `L34-489`)；注：C++ `layered_map_planner` 已为存根 | **小幅适配**（保留 6 层 26 邻域 3D A*，M2 补充路径平滑与多目标接口） |
| `/local_cost_volume_apf` | **存在且运行** | `my_mission/my_mission/local_cost_volume_apf.py` (`LocalCostVolumeAPF`, `L38-615`) | **直接复用 / 小幅适配**（修正 raytrace 起点加 `+0.14m` 雷达偏置） |
| `/global_replan_manager` | **存在（未注册 setup.py）** | `my_mission/my_mission/global_replan_manager.py` (`GlobalReplanManager`, `L18-120`) | **小幅适配**（通过 SkySentinel Overlay 封装标准启动入口） |
| `/camera_capture_node` | **存在且运行** | `my_mission/my_mission/camera_capture_node.py` (`CameraCaptureNode`, `L15-67`) | **保留继承（M4–M6 工业巡检）**；接口 `/camera/capture` (`std_srvs/Trigger`)，订阅 `/drone/camera/image_raw`，输出 `snap_<ms>.jpg` |
| `/layered_path_offboard` | **存在且运行** | `my_mission/my_mission/layered_path_offboard.py` (`LayeredPathOffboard`, `L49-832`) | **必须重构/接入 SafetyGuard（M2/M3）**；当前无外部任务完成事件/Action、无偏航对准目标控制、不支持空中连续多航点巡检 |
| `nav2_mode_b.yaml` | **存在但未启用** | `drone_ws/nav2_mode_b.yaml` | 已被自研 `layered_global_planner` 取代，归档留存不启用 |
| `start_mode_b_stack_to_offboard.sh` | **存在** | `drone_ws/start_mode_b_stack_to_offboard.sh` (`L1-463`) + `mode_b_startup_gate.py` | M2 参考其门禁顺序，在 SkySentinel 中建立受控启动入口并与 Mode A 互斥 |

### 3.2 Mode B 现有外部接口（供 M2/M3/M4–M6 继承）

- **目标接入**：`/mode_b/goal`（`geometry_msgs/PoseStamped`, `frame_id="camera_init"`）
- **任务启动**：`/mode_b/start_mission`（`std_srvs/Trigger`）
- **全局与局部规划输出**：`/mode_b/global_path`、`/layered_path`（`nav_msgs/Path`）、`/mode_b/velocity`（`TwistStamped`）、`/mode_b/velocity_valid`（`Bool`）、`/mode_b/replan_request`（`Bool`）
- **高度地图**：`/octomap_full`（`octomap_msgs/Octomap`）、`/projected_map`、`/height_layers/z_{1_00,1_25,1_50,1_75,2_00,2_25}`（`nav_msgs/OccupancyGrid`, `TRANSIENT_LOCAL`）
- **拍照服务（M4–M6 巡检继承）**：`/camera/capture`（`std_srvs/Trigger`，返回保存的 `.jpg` 绝对路径；参数 `image_topic`、`output_dir`、`max_frame_age_s`）

---

## 4. 复用分类总表（A / B / C / D）

| 分类 | 模块清单 | 说明 |
|---|---|---|
| **A. 直接复用** | `fast_lio`、`lio_px4_bridge`、Mid-360 Gazebo 插件、PX4 SITL、MicroXRCEAgent、`sky_sentinel_world`、`sky_sentinel_gt_plugin`、`my_mission/fuel_input_bridge`、`waypoint_generator`、`exploration_manager/exploration_node`、`plan_manage/traj_server`、`octomap_server`、`my_mission/camera_capture_node` | 全部通过容器 Underlay 复用，零源码修改 |
| **B. 小幅适配** | `exploration_node` 工业管廊参数（`mode_a_tunnel.yaml` / `mode_a_exploration.launch.py`）；M2 阶段的 `octomap_height_layer_server`、`layered_global_planner`、`local_cost_volume_apf`、`global_replan_manager` | 通过 SkySentinel Overlay 参数/Launch 适配，不改原工程 |
| **C. 必须重构/隔离** | `fuel_pos_cmd_to_px4.py`、`mode_a_offboard_mission.py`、`layered_path_offboard.py` | 强耦合 PX4 Offboard 且缺乏 M0.6.2 SafetyGuard / 偏航对准 / 多目标任务生命周期；M1 彻底隔离不启动，后续与 M0.6.2/M0.6.3 控制层整合 |
| **D. 确实缺失，新增** | `sky_sentinel_exploration`（`tunnel_zones.py`、`termination_policy.py`、`control_isolation.py`、`exploration_supervisor.py`、`gazebo_kinematic_driver.py`、`scripts/m1_mode_a_start.{py,sh}`） | 补齐工业管廊多区域映射、探索历史记录、终止条件判定、覆盖率/效率评价、控制权与进程互斥 |

---

## 5. 八项遗留集成问题核查与处置

| # | 遗留集成问题 | 审计核实结果 | M1 处置与 M2 规划 |
|---|---|---|---|
| 1 | Mode A 与 Mode B 地图格式不同 | Mode A 用固定边界稠密 3D `SDFMap`（无导出接口）；Mode B 用动态 `OcTree` + 6 层 2D `OccupancyGrid` | M1 明确边界；M2 在 Mode A 探索期间同步挂接只读 `octomap_server` 或离线点云转 `.bt` 交接 |
| 2 | TF / frame 映射 | FAST-LIO2 与 `MapROS` 用 `camera_init`，FUEL 可视化/`traj_server` 硬编码 `world`，SkySentinel `world` 原点在 `(0,0,0)` 而 `camera_init` 在 `(4,14,0.055)` | M1 通过 `WorldAnchor` 显式转换 `camera_init <-> world`，禁止直接混用 |
| 3 | Mode A -> Mode B 地图交接未实现 | 确认原工程无交接链路，Mode B 启动脚本未传 `octomap_path` | 记录为 M2 首要集成项（`octomap_saver` 持久化 `.bt` -> Mode B `octomap_server` 加载） |
| 4 | 两套控制链不能同时控制同一 PX4 | Mode A (`fuel_pos_cmd_to_px4`) 与 Mode B (`layered_path_offboard`) 均独占 `/fmu/in/*` | M1 实现 `control_isolation.py` 周期检查 `/fmu/in/*` 发布者数=0 且检测 Mode B 节点冲突 |
| 5 | Mode A 探索记录与终止条件缺失 | 原 FUEL 仅 `NO_FRONTIER -> FINISH`，无覆盖率、区域历史与规划停滞保护 | M1 已在 `exploration_supervisor.py` 与 `termination_policy.py` 完整实现 |
| 6 | Mode B 目标接入、完成事件与生命周期 | 仅支持 `/mode_b/goal` 单目标 + 起飞-拍照-降落，无完成事件 Topic/Action、无空中多航点续飞、无目标偏航对准 | 记录为 M2/M3 `inspection_mission_manager` 改造需求 |
| 7 | 六层高度投影与可通行区域核验 | `octomap_height_layer_server.cpp:258-264` Rule 3 将未知体素按 2D `/projected_map` 降级为 FREE，且高度仅覆 `[0.80, 2.45]m` | 记录为 M2 安全审计项（结合工业管廊 4.5m 净高与顶棚管线校验） |
| 8 | 启动脚本控制权与进程互斥 | 原 `start_mode_a_stack.sh` / `start_mode_b_stack_to_offboard.sh` 相互独立 | M1 `m1_mode_a_start.py` 内置冲突进程检测、PID 进程组隔离停止与 `sitl_control` fail-closed 阻断 |
