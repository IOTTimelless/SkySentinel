# GCS-2 地图、航线与 KINEMATIC 控制设计

## 目标

在 GCS-1 真实 ROS 只读链路上增加受控的本地 KINEMATIC 仿真操作。前端只调用 Gateway；Gateway 只调用已有 Motion 服务；Motion 继续拥有唯一运动执行权和安全门控。

## 非目标

本轮不连接真实无人机，不执行 PX4 解锁或动力学飞行，不重写 Mode A/Mode B 规划器，不把 Ground Truth 注入控制或感知链路，不实现 GCS-3 的完整载荷归档。

## 方案

保留三种候选方式：前端直接发 ROS（违反分层和安全边界）；Gateway 新写一套运动控制（重复 Motion）；Gateway 作为类型化服务适配器调用现有 MotionCommand、ExecutePath 和 TriggerMission。采用第三种，因为它复用已验证的 UnifiedPathTracker，并能集中执行模式、状态新鲜度、路径 revision 和请求格式校验。

## 控制契约

- GCS_MODE=OBSERVE_ONLY 是默认值，所有控制请求拒绝。
- GCS_MODE=KINEMATIC 才允许 HOVER、PAUSE、RESUME、LAND、ABORT 等命令和航点执行。
- MotionStatus 必须在线且 age_s < 2s；否则拒绝命令。
- 航点为 world 坐标，revision 必须单调递增，最多 64 个点，坐标必须有限。
- 服务响应只表示机器人接受或拒绝；实际位置、状态和终态仍由 MotionStatus/Odometry 反馈确认。

## 实现边界

Gateway 新增 control_policy.py 和三个本地 REST 入口。前端只增加受门控的控制按钮。地图与路径规划继续由已有 Navigation/Mapping 模块承担；本轮不在 Web 层重写规划算法。

## 验收

先完成静态契约测试，再在现有 skysentinel-dev 容器中用 gazebo_kinematic 做一次连续仿真，记录 Gateway 请求结果、MotionStatus、Odometry 和无 /fmu/in/* 发布。OBSERVE_ONLY、过期状态、重复 revision 和未知命令必须有拒绝证据。
