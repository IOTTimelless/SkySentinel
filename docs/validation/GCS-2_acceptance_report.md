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
