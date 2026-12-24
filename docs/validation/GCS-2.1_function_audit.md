# GCS 2.1 功能审计

基线：main / b8f791f。2026-12-24，在已有 skysentinel-dev 容器、只读 mid360-uav-sim Underlay 和 10 个 Overlay ROS 2 Package 下核对。历史验收结论与本次复验分别记录。

| 功能 | 基线分类 | 实际入口及职责 | 本轮处理 |
|---|---|---|---|
| 生命周期、外部场景切换 | 已实现且历史验证通过 | start.sh、stop.sh、scripts/skysentinel_runtime.py；常驻 Gateway 代理场景 Bridge | 复用并实测切换、停止和 SSE 状态更新 |
| 实时位置、点云、相机、任务 | 已实现且历史验证通过 | gateway.py 的 ROS 订阅、snapshot；frontend/app.js；map_renderer.js | 飞行仪表增加姿态、三轴速度、接收数据时效；补齐缺失状态反馈 |
| 三维模型、飞行仪表 | 已实现但体验需要改善 | map_renderer.js 及 app.js 的实时渲染 | 使用真实姿态，历史未知姿态以位置点呈现 |
| 地图交接及同场景导航 | 已实现但尚未完整验证 | route_planner_node.py、Mission、Motion；Gateway 的计划和任务接口 | 实测 A 区交接首次失败、再次成功，保留故障证据 |
| 设备视觉与巡检档案 | 已实现且历史验证通过 | Perception、ArchiveStore、Gateway 媒体接口 | 保留 T1/T2 归档，扩展飞行日志关联 |
| 历史 ULog 提取 | 已有专用历史工具，未具备通用分析工作区 | scripts/m063_ulog.py 的 records 函数仅服务历史阶段指标 | 使用 pyulog 解析通用多实例数值通道 |
| 飞行日志生命周期、曲线及回放 | 尚未实现 | 基线无相应正式页面和接口 | 新增 gateway/flight_log.py 与 frontend/js/flight_log.js，复用 SQLite 档案 |
| 结构化诊断事件 | 已有档案事件，体验需要改善 | ArchiveStore.add_event，错误中心 errors.js | 增加查询、搜索、导出和运行状态事件 |
| 真机、QGC、当前 SITL 飞行 | 本轮不在授权范围 | Motion 既有门禁 | 历史真实 ULog 离线读取；L4 NOT RUN |

## 接口边界

Gateway 读取 MotionStatus、Odometry、IMU、Mission 状态、探索/交接与 Perception 反馈，原有控制链经 Mission → Navigation → Motion。飞行分析 API 只读解析已归档数据，导入仅写入档案。日志不参与规划、安全控制、定位或感知识别。历史 GT 仅用于评估。实际源码及本轮运行结果见 [GCS 2.1 验收报告](GCS-2.1_acceptance_report.md)。
