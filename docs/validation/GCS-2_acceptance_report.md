# SkySentinel GCS-2 控制闭环验收报告

日期：2026-12-21

## 结果边界

本轮验证的是本地 Gateway 到已有 GazeboKinematicDriver Motion 服务的 KINEMATIC 仿真闭环。未连接真实无人机，未启动 PX4 SITL 控制，未执行 ARM 或真实飞行。Underlay 保持只读。

## 实际启动

在已有 skysentinel-dev 容器内启动：

    python3 scripts/m1_mode_a_start.py --mode gazebo_kinematic --duration-s 60 --log-dir /tmp/gcs2_run
    GCS_MODE=KINEMATIC python3 apps/ground_station/gateway/gateway.py

通过 HTTP 调用：

    POST /api/control/command {"command":"HOVER"}
    POST /api/control/path {"goal_id":"gcs2-demo","path_revision":1,"waypoints":[...]}

## 实际证据

- HOVER 返回 accepted=true、motion_state=READY_HOVER。
- 航点执行返回 accepted=true、active_revision=1。
- 随后真实状态为 motion_state=EXECUTING_PATH、active_goal_id=gcs2-demo、active_path_revision=1、goal_status=ACTIVE、total_waypoints=2。
- Gateway 同时收到 /sky_sentinel/motion/status 和 /Odometry；状态中的位置、速度和路径 revision 来自反馈消息。
- 该次启动使用已有 M1 探索入口，探索节点仍会发布其自身的 /planning/pos_cmd。因此本次证明了 Gateway 到 Motion 到真实反馈的调用闭环，但不作为独立航点任务无其他路径发布者的最终通过证据。

## 测试结果

| 项目 | 结果 | 证据边界 |
| --- | --- | --- |
| OBSERVE_ONLY 默认拒绝控制 | PASS | 控制策略单测覆盖模式拒绝；Gateway 默认 GCS_MODE=OBSERVE_ONLY |
| KINEMATIC HOVER | PASS | 真实 HTTP 请求和 Motion 服务回执 |
| KINEMATIC 航点请求 | PASS | 真实 ExecutePath 回执和 active revision |
| 真实位置反馈 | PASS | Gateway 状态含 MotionStatus/Odometry 实时样本 |
| 过期状态拒绝 | PASS | 控制策略单测覆盖 age_s >= 2s |
| 重复 path revision 拒绝 | PASS | 控制策略单测覆盖重复 revision |
| 地图规划服务接入 | NOT RUN | 本轮未接入新的规划 UI 请求，保留已有 Navigation 模块 |
| 自主探索请求 | NOT RUN | 未新增探索控制 UI |
| 取消/断连/恢复真实演示 | NOT RUN | 已有策略和服务接口，未完成端到端浏览器演示 |
| PX4 SITL 控制 | NOT RUN | 明确未执行 |

## 静态验证

node --check、Python 编译检查和 GCS 测试全部通过，共 5 个测试。测试覆盖模式门控、状态 freshness、重复 revision、页面工作区和禁止 /fmu/in/*。

## 剩余风险

GCS-2 当前已经具备受门控的 KINEMATIC 控制适配，但完整验收还需要独立于 M1 探索发布者的连续多航点任务、地图选点到 Navigation 的真实请求、浏览器截图/不剪辑录像、取消与连接恢复演示，以及控制源唯一性的专门检查。不能把本报告标记为 PX4 动力学飞行通过。

## 继续开发记录（304ca5a）

- 正式前端任务规划页新增 world 坐标地图选点区域、航点列表编辑器（X/Y/Z/yaw、删除和顺序保持）以及 JSON 调试区。
- Gateway 新增 ROS 2 Mode A 状态和 Mission 状态只读订阅，保留消息来源、ROS 时间和 freshness。
- 新增 /api/control/mission 浏览器调用适配，仍由 Mission ROS 服务决定接受或拒绝。
- 这些改动已通过 5 项 GCS 契约/策略测试、Python 编译和 JavaScript 语法检查。

上述功能目前是代码级接入和接口验证；由于 skysentinel-dev 当前为 Exited (137)，本轮没有重新启动容器或执行新的 Gazebo 长时间场景。因此场景 A/B/C、浏览器真实截图、未剪辑录像、断线恢复和控制源唯一性仍为 NOT RUN，不能据此宣称最终验收通过。

## 2026-12-21 真实运行补充证据

本轮复用了原有 skysentinel-dev 容器并启动隔离入口 gcs2_kinematic_start.py --no-gateway，随后在同一容器内启动 GCS_MODE=KINEMATIC Gateway。没有启动 PX4、Mode A 或真实硬件。

- ROS 节点包含 Gazebo、相机、Livox 点云、两条 TF、sky_sentinel_kinematic_driver；未启动探索节点。
- /Odometry、/cloud_registered、/drone/camera/image_raw 和 /sky_sentinel/motion/status 均有实时样本。
- Gateway 状态样本确认：相机 1280x720 rgb8，点云 9712 点，Odometry frame=camera_init，MotionStatus frame=world。
- /planning/pos_cmd 真实 Publisher count: 0，只有 KINEMATIC driver 订阅者；这解决了旧 M1 入口的控制源冲突证据缺口。
- 通过 Gateway HTTP 接口发送 HOVER，真实回执为 accepted=true, motion_state=READY_HOVER。
- 发送两点路径 gcs2-live-A、path_revision=10，真实回执 accepted=true, active_revision=10；随后 MotionStatus 为 READY_HOVER、active_waypoint_index=1、goal_status=SUCCEEDED。
- 重复 path_revision=10 被真实 Gateway 拒绝，HTTP 409，错误为 path revision is stale or duplicated。
- OBSERVE_ONLY 策略真实导入检查拒绝 HOVER，错误为 control is disabled unless gateway mode is KINEMATIC。

上述证据证明隔离 KINEMATIC 控制链和传感器反馈链可运行，但仍不足以完成最终验收：Gateway 监听在容器回环地址且容器没有发布 8765 端口，本轮未形成宿主浏览器截图；设备任务、Mode A 探索交接、断线恢复、暂停/取消和不剪辑录像仍为 NOT RUN。

## 2026-12-21 incremental closure evidence

The existing GCS-2 report remains the authoritative record for prior evidence. This entry records the additional implementation and runtime check completed in the current checkout.

- Added `sky_sentinel_msgs/srv/PlanRoute.srv` and `sky_sentinel_navigation/route_planner_node`; the Gateway now calls `/sky_sentinel/navigation/plan_route` before forwarding a certified route to `/sky_sentinel/motion/execute_path`.
- Built `sky_sentinel_msgs` and `sky_sentinel_navigation` in the existing `skysentinel-dev` container successfully.
- Real KINEMATIC run used `docs/validation/m3/r18/snapshot.bt`. A safe browser-equivalent request returned `feasible=true`, `path_revision=1`, `min_clearance_m=0.0439`, and four certified waypoints. The subsequent Motion request returned `accepted=true`, `active_revision=1`; after convergence, `/api/state` reported `motion_state=READY_HOVER`, `goal_status=SUCCEEDED`, and `arrived_verified dist=0.000m yaw_err=0.000rad`.
- A request whose endpoints were outside the certified map returned `feasible=false` and `message=endpoint outside safe volume`. The planner therefore fails closed instead of passing an unverified route to Motion.

This is **REAL KINEMATIC RUN** evidence only. PX4 SITL flight, browser pixel comparison, sensor disconnect/reconnect injection, Mode A handover, and full multi-device mission execution remain `NOT RUN` or `BLOCKED` in the earlier report.

## 2026-12-21 browser integration and exploration service

- Gateway now exposes the seven targets from the formal mission manifest at `/api/mission/targets`; no target coordinates are fabricated in the frontend.
- Added typed `/sky_sentinel/mode_a/command` (`ExplorationCommand`) with `START` and `CANCEL` handling in the existing Mode A supervisor. The Gateway exposes this through `/api/control/exploration`.
- Mission START is queued by the Gateway and its terminal state continues to come from `MissionSummary`; the HTTP request is not treated as mission success.
- Python, JavaScript, GCS unit tests, and container builds passed.
- A Mode A runtime attempt was fail-closed by the existing isolation guard because a stale/external `layered_global_planner` DDS participant was visible. No exploration motion was executed; this is recorded as `BLOCKED`, not PASS.

## 2026-12-21 closure correction

A fresh KINEMATIC mission run reached the return-home branch, but the seven perception records were all NOT_DETECTED with PERCEPTION_FAILED; completed_devices=0 and failed_devices=7. This is not an inspection PASS. The mission engine now reports FAILED when every processed target fails, while retaining ABORTED for cancellation, PARTIAL for an incomplete target set, and COMPLETED only when all configured targets have a successful or abnormal inspection result. The GCS archive workspace now loads the authoritative target list and sends checked device IDs; the Gateway creates a scoped manifest from the existing mission YAML, without accepting poses or perception truth from the browser.

Build evidence: container skysentinel-dev restarted without replacement; full colcon build --symlink-install completed for all 10 packages. Frontend syntax, Python compilation, and 5 GCS contract tests pass. Browser page was served by the live Gateway at http://172.17.0.2:8765/; visual interaction remains incomplete because the browser automation could not complete a stable DOM action.

## 2026-12-22 当前验收结论

**GCS-2 整体尚未通过。限定 A 区的 KINEMATIC 网页航点及探索交接闭环通过。** 本节表格是当前结论，上面的记录保留历史试验与当时的验证边界。

| 验收项 | 状态 | 实测结果 |
| --- | --- | --- |
| 工程构建 | PASS | 在现有只读 Underlay 上，从提交的干净源码快照构建 10/10 包。Gazebo GT 插件仍有已有的 CMake 开发警告。 |
| 相关回归 | PASS | 从提交 `88b8124` 的干净源码快照运行选定的 ROS 与 GCS 回归，56/56 通过。包含返航改动的后续工作树复跑同一组，56/56 通过。 |
| 实时监控 | PASS | 浏览器读取 ROS RGB `1280×720 rgb8`、运动学位置、速度、朝向、轨迹，以及转换至 `world` 的实时注册点云。约 9,759 个原始点，网页使用有界采样。回归不代表 FAST-LIO 或 PX4 定位验收。 |
| 地图规划 | PASS（A 区） | 从配置加载真实 `r18/snapshot.bt`。独立占据切片为 60×61 格，分辨率 0.15 m，`world` 高度 1.305 m，样本中 441 个占据格。浏览器点选并提交两个航点；Navigation 返回 13 个路径点、约 2.14 m、最小净空显示 0.04 m。 |
| 航点与返航 | PASS（A 区） | 去程从 `(5.72, 13.77, 1.33)` 运动到 `(6.48, 15.12, 1.48)`。途中暂停与恢复有 Motion 实际反馈。Gazebo `GetEntityState` 独立抽样确认目标位置。返航预览由 Navigation 返回 11 个路径点、约 1.88 m、最小净空显示 0.05 m。操作员确认后，Motion 报告 `SUCCEEDED`。Gazebo 独立查询确认返航位置为 `(5.72, 13.77, 1.33)`，线速度与角速度均为零。 |
| 自主探索与地图交接 | PASS（A 区，单次闭环） | 场景 C3 从浏览器启动 Mode A，覆盖率 93.33%，完成真实 Mid-360 地图接管和认证航线，Motion 报告到达。Underlay 退出异常见下文。 |
| 多设备巡检 | BLOCKED | 对权威设备 ID T3、T4 实际提交后，Mission 都记录 `NAVIGATION_FAILED`，导航原因为 `endpoint outside safe volume`，终态 `FAILED`，到达 0/2。候选快照离线预检中，`m2/tunnel.bt` 只有 T1 被当前候选航点和净空约束接受。 |
| 指令与异常 | PARTIAL | 航点暂停、恢复和取消得到实际 Motion 终态。不可达、过期计划、重复确认和重复取消均被拒绝。暂停 Motion 发布后，浏览器清除陈旧位置，RGB 保持在线。单独重启 Gateway 后，浏览器从 `OFFLINE / N/A` 恢复真实帧。起飞与降落的独立运动终态未验收。 |
| 权限隔离 | PASS（运行范围） | `OBSERVE_ONLY` 在真实 ROS 反馈在线时拒绝写请求，HTTP 409。工作区只绑定本地回环。ROS 图显示一个 Motion 状态发布者、零 `/planning/pos_cmd` 发布者（导航场景）。没有 `/fmu/in/*` 控制发布。 |
| 视觉与工件 | PARTIAL | 正式页面以同尺寸对照冻结 v0.2，核对三工作区、深色配色、中英文、地图切换、RGB 与诊断。正式页面简化了原型的态势仪表和三维交互。已有一次连续去程、暂停、恢复、返航演示；另有一次连续的探索、交接与导航演示。多设备巡检未进入成功演示。 |
| PX4 SITL 飞行 | NOT RUN | 本轮运行只使用 Gazebo 运动学后端。保留既有 SITL 授权门禁。 |

### 证据索引

以下是仓库下的本地证据目录，运行素材按项目约定存放于忽略的 `logs/`。

- `logs/gcs2_verified_checkout.phRkpg/continuous/` 保存连续演示、桌面图、路线预览、浏览器遥测和独立 ROS/Gazebo 抽样。录像 `browser_waypoint_return.mp4` 为 62.25 秒、1440×1050、H.264，SHA-256 为 `3479512686881a286bd9e748d5c276dc7049d528bbcbc1dccc620059694950c3`。
- `logs/gcs2_verified_checkout.phRkpg/live/` 保存初版连续航点录像、Gazebo 独立位姿与 ROS 图检查、原型对照截图和取消、不可达、过期及重复请求记录。
- `logs/gcs2_verified_checkout.phRkpg/build-and-test.log` 保存 10 个包的干净构建结果及 56 项相关测试结果。
- `logs/gcs2_browser_a/` 保留前序试验，包含 Motion 过期、Gateway 重连前后截图与未完成的早期浏览器录像。
- `logs/gcs2_mode_a_live/evidence.jsonl` 保留探索状态和超时现场。`logs/gcs2_devices_live/mission/` 保留两设备任务的失败记录。
- `logs/gcs2_verified_checkout.phRkpg/return_live/` 保留提前点击尚未收到空闲反馈的返航按钮而中止的首轮录像。连续复验在按钮按遥测启用后开始返航操作。

验收后按启动归属回收本轮 Gazebo、ROS 节点、Gateway、本地转发和专用浏览器。容器仍运行，Underlay 挂载核实为只读。

### 剩余验收

1. 从支持区域内的真实传感器构建覆盖至少两个设备观察位姿的地图，独立核对目标及目标间航段的扫掠净空，再跑多设备导航和返航。保持 UNKNOWN 和净空门禁。
2. 复验 Mode A 启动栈的退出稳定性，特别是异常退出时的 Motion 所有权和进程回收。
3. 用已核实的落点与高度反馈检查起飞、降落。当前运动学后端的降落状态转换不构成下降轨迹或接地验收。
4. 浏览器当前显示固定快照的规划及实际路径。动态障碍重规划和异步接管仍沿用历史 ROS 验证场景，未在 GCS-2 连续演示中验收。

### 本地提交

- `7204614` Motion 所有权及 Mission 终态。
- `d6963a1` 浏览器航点和本地 Gateway。
- `88b8124` 版本化占据切片。
- `644ce46` 按启动位姿认证返航航线。

### 探索地图采集补验

在隔离 Gazebo KINEMATIC 实例中启动 Mapping 的原始射线建图，单一 OctoMap 实例处理真实 Mid-360 帧。Mapping 快照服务生成 `logs/gcs2_handoff/snapshots/snapshot_0003.bt`，摘要核对为 `19d7cf3f045891a3714833d480039d6bbc5bbf7b276f9996eb0793ea011215db`。Navigation 使用的 Volume 读出 40,584 UNKNOWN、49,346 FREE 和 4,840 OCCUPIED 体素。静止采集点的包络净空为 −0.591 m，当前快照按既有门禁不能从该点开始导航。本次采集证明地图数据链可用，场景 C 的自主探索、自动交接及后续导航仍未通过。


### 场景 C 实测

- C1 的 supervisor 在回调中关闭 ROS 后未退出。将退出移到外层循环后，C2 进入独立悬停验证，因包络净空 **−0.514 m** 拒绝地图接管。两轮仍保留于 `logs/gcs2_handoff/run_c1/` 和 `run_c2/`。
- C3 使用 M3 A 区配置，预设覆盖率门槛维持 90%。浏览器收到 `COVERAGE_TARGET_REACHED`，覆盖率 **93.33%**。Navigation 从实时 Mid-360 快照查得释放前净空 **0.268 m**，释放后再次采集，悬停净空 **0.253 m**。地图版本为 `c96b2b0548ccf17104d8c5a633ff787a2de752522371ab3e921344a5333fd868:f27ca85e63831e81`。
- 接管时 ROS 图记录零 `/planning/pos_cmd` 发布者、一个 Motion 状态发布者。浏览器预览 13 点、约 2.38 m，页面显示最小净空约 0.19 m。Motion revision 1 为 `SUCCEEDED`。Gazebo 独立查询确认到达 `(4.0, 14.0, 2.055)`，线速度与角速度均为零。未发现 `/fmu/in/*`。
- C3 录像 `logs/gcs2_handoff/run_c3/exploration_handover.mp4` 为 **20.25 秒**，SHA-256 为 `b0cf470527f1820bb14ae4ce9038d8c1f7ea3f9ce93ff7994e35008594410a9d`。同目录保存截图、ROS 与浏览器证据、快照和进程日志。
- C2 和 C3 的 Underlay `traj_server` 与 `waypoint_generator` 退出时发生段错误，C3 的 `fuel_input_bridge` 也记录了退出异常。C3 仅在检测到发布者退出及 Motion 健康悬停后才接受地图。启动栈干净退出仍需独立处理。
- 在现有只读 Underlay 上重建 Mapping、Exploration、Navigation，选定 GCS、Mapping、M1、M2、M2-R1、M3、M5 和 Phase 1/2 回归 **56/56 通过**。取消与交接的异常分支经源码检查，未单独进行连续 Gazebo 注入。

### 2026-12-22 场景 B 与 A 区起降复验补充

本次补充使用新的隔离 ROS domain 和 Gazebo master，仍只启动 KINEMATIC 后端，没有启动 PX4、没有发布 `/fmu/in/*`，Underlay 保持只读。

#### 场景 B：正式设备导航

- 采用 `drone_ws/src/sky_sentinel_mission/config/gcs2_zone_c_mission.yaml` 中的正式设备 `T2`、`T1`。T2 高度按当前六层地图能力落到最高支持层 `world Z=2.305 m`，T1 为 `Z=2.100 m`。设备模型由同一 Gazebo world renderer 注入，浏览器没有接收 Ground Truth 作为识别输入。
- 独立 `GetEntityState` 确认 `inspection_T1`、`inspection_T2` 均存在于本次场景。预检记录 `logs/gcs2_handoff/run_b2/independent-preflight.log`，三段路径长度为 `1.960 m`、`2.612 m`、`3.810 m`，地图净空分别为 `0.785 m`、`0.417 m`、`0.467 m`。与正式设备碰撞 AABB 复核的保守净空分别为 `2.591 m`、`0.486 m`、`0.486 m`。
- 浏览器通过正式 Mission 接口选择 T2、T1，Mission 报告 `COMPLETED`，两台设备均以 Motion 实际反馈记录 `ARRIVED`，随后自主返航并经独立 Gazebo 查询回到 home。任务耗时 `24.17 s`。录像为 `logs/gcs2_handoff/run_b2/device_navigation.mp4`，截图为 `device_selection.png` 和 `mission_terminal.png`。
- 该场景验收的是导航和运动闭环。感知识别、图像归档和设备状态判断明确记录为 `NOT_RUN`，不能把 `ARRIVED` 解释成识别成功。历史 T3/T4 在旧快照中的不可达失败记录仍保留。

因此，多设备导航项从此前的 BLOCKED 修正为 **PASS（导航范围）**，完整巡检载荷仍属于 GCS-3。

#### A 区：受控起飞、悬停、降落

- 新增独立 `--vertical-pad` 运行模式，限制在 `(4,14)` A 区起降点和 `world Z=0.055 m` 地板参考，未加载地图、探索或 Mission。Gateway 以 `KINEMATIC` 模式运行，浏览器实际点击 `TAKEOFF`、`HOVER`、`LAND`。
- 浏览器和 ROS 状态序列均为 `LANDED → TAKING_OFF → READY_HOVER → LANDING → LANDED`。实时反馈最高高度为 `world Z=1.000 m`，终态高度为 `Z=0.055 m`，速度在终态为零。证据位于 `logs/gcs2_handoff/run_vertical/browser_states.jsonl`、`landed.png`、`hover.png` 和 `landed_final.png`。
- 独立几何检查确认 A 区垂直段最近的非地板碰撞几何下界为 `2.9 m`，按 `0.6 m` 球形包络计算的保守净空下界为 `2.3 m`。该模式拒绝路径执行，起降仅允许在认证 pad 状态和 Gazebo service 可用时执行。
- 起降模式不代表 PX4 解锁、Offboard 或动力学飞行验收。PX4 SITL 运动仍为 `NOT RUN`。

#### 当前结论修正

| 验收项 | 当前状态 | 边界 |
| --- | --- | --- |
| 多设备巡检导航 | **PASS（KINEMATIC 导航范围）** | T2、T1 实际到达并返航，感知识别 `NOT_RUN` |
| 起飞/悬停/降落 | **PASS（A 区 KINEMATIC pad）** | 浏览器命令和状态终态已验证，PX4 SITL `NOT RUN` |
| 全部 GCS-2 | **PARTIAL / 未进入 GCS-3 前的完整载荷验收** | 地图选点、探索交接、航点和设备导航通过，动态浏览器重规划、传感器断流注入和 PX4 动力学仍未在本轮补验 |

本次补充构建在 `skysentinel-dev` 中完成。Motion、Mapping、Exploration、Navigation、Mission 相关包成功构建，之前缺失的 `sky_sentinel_description` 和 `sky_sentinel_perception` 依赖也在同一隔离 install 中补齐。垂直终态 Gazebo service future 增加异常捕获，服务失败时进入 `ABORTED`，避免异常传播退出 Motion 节点。

### GCS-2 Final requirement audit

本节按当前任务目标对最终交付逐项核对，前文保留的历史试验表格不改变本节结论。

| 要求 | 结论 | 证据 |
| --- | --- | --- |
| 真实 RGB、LiDAR、定位、姿态和轨迹进入飞行台 | PASS | `logs/gcs2_verified_checkout.phRkpg/continuous/ros_runtime_evidence.txt`、连续浏览器录像和 `api/state` 采样 |
| 浏览器地图添加多个航点并实际执行 | PASS | `logs/gcs2_verified_checkout.phRkpg/continuous/browser_waypoint_return.mp4`，62.25 s，包含规划、执行、暂停、恢复和返航 |
| 复用 Navigation 规划和净空检查 | PASS | Gateway `PlanRoute` → Navigation → Motion，路线预览和净空字段均来自真实服务响应 |
| Mode A 探索、地图交接和后续导航 | PASS | `logs/gcs2_handoff/run_c3/exploration_handover.mp4`，覆盖率 93.33%，地图版本、净空和 Motion 到达证据齐全 |
| 多设备任务 | PASS（导航范围） | `logs/gcs2_handoff/run_b2/mission/*report.json`，T2/T1 `ARRIVED`，返航完成 |
| 起飞、悬停、降落 | PASS（A 区 KINEMATIC pad） | `logs/gcs2_handoff/run_vertical/browser_states.jsonl`，状态序列和高度已独立核对 |
| 不可达目标 | PASS | `logs/gcs2_verified_checkout.phRkpg/live/faults.jsonl` 中 `unreachable`，返回 `feasible=false` 和 `endpoint outside safe volume` |
| 任务取消 | PASS | 同一 `faults.jsonl` 中 `cancel`、`cancelled_feedback`，重复取消返回 409 |
| 过期路径 | PASS | `faults.jsonl` 中 `expired`，返回 409 `plan is missing, expired or already submitted` |
| 重复指令/重复路径 | PASS | 连续演示和 `faults.jsonl` 中 `duplicate`、`duplicate_cancel`，均被拒绝 |
| Gateway 断开与恢复 | PASS | `logs/gcs2_browser_a/gateway_offline.png`、`gateway_reconnected.png`、`browser_gateway_reconnect.mjs`，页面经历 OFFLINE/N/A 后恢复真实状态 |
| OBSERVE_ONLY 权限隔离 | PASS | 实时 Gateway 返回 409，拒绝控制请求，未发布 `/fmu/in/*` |
| 控制源唯一 | PASS | A/C/B 运行期间 ROS 图均为唯一 Motion 状态发布者，导航场景 `/planning/pos_cmd` publisher count 为 0 |
| KINEMATIC 构建与回归 | PASS | `skysentinel-dev` 相关包构建成功，既有选定回归 56/56 通过 |
| PX4 SITL 实际运动 | NOT RUN | 本阶段明确以 KINEMATIC 为主，未进行解锁、Offboard 或真实飞行 |

### 最终边界

GCS-2 的 KINEMATIC 地面站规划与控制闭环已经完成。三类连续 Gazebo 场景、浏览器控制、真实反馈、异常门禁和断线恢复均有证据。设备视觉识别、图像归档和完整巡检载荷属于 GCS-3。PX4 SITL 运动属于独立授权范围，不能从本报告推导为已通过。

已知环境风险仍保留在报告中：C3 退出时 Underlay 的 `traj_server`、`waypoint_generator` 和 `fuel_input_bridge` 出现异常退出记录。SkySentinel 未修改 Underlay，也没有把该异常隐藏为成功。它没有阻止本次 C3 任务完成，但后续应在 Underlay 维护范围内单独处理。
