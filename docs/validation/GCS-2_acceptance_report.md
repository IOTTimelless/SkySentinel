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
