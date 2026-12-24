# Ground Station REST / SSE 接口

正式地面站由 `apps/ground_station/frontend` 通过本地 Gateway 访问。Gateway 绑定 IPv4 loopback，默认端口 `8769`（通过根目录 `./start.sh` 启动；兼容 `GCS_PORT` 覆盖与旧版内部端口 `8765`）。浏览器状态来自 ROS 2 反馈，缺失或超过时效的数据由前端显示为 `N/A` 或离线。

## 只读接口

- `GET /api/health` 返回 Gateway 模式、ROS 可用性和各数据源的 topic、类型、时间戳、序列及接收时间。
- `GET /api/state` 返回前端状态快照，包括 Motion、Odometry、轨迹、点云、RGB、Mission、Perception 和地图信息。
- `GET /events` 提供状态快照的 SSE 事件流。
- `GET /api/archive/mission/<mission_id>`、`GET /api/archive/report/<mission_id>.html` 和 `GET /api/archive/report/<mission_id>.json` 读取已归档任务与报告。

## 受限业务接口

任务规划、巡检、拍照、录像和人工复核接口由 Gateway 做模式、时效、重复请求、Motion 所有权和路径版本校验。`OBSERVE_ONLY` 拒绝运动控制。Gateway 不创建 `/fmu/in/*` 发布者，不调用 Gazebo 状态修改服务作为控制路径。

接口字段以 `apps/ground_station/contracts/gcs_state.schema.json`、Gateway 实现和 ROS 2 Msg/Srv 定义为准。本文只记录稳定入口，具体字段变更应同步更新契约和测试。


