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


## GCS 2.2 飞行日志与诊断（ULog 标准格式）

| 方法 | 路径 | 用途 |
|---|---|---|
| GET | /api/flight-logs | 日志索引（`format=ULOG`、来源 `SKYSENTINEL_ULOG` / `PX4_ULOG`、状态、场景、坐标系、时间域、run_id、mission_ids、大小、SHA-256、字段覆盖及采样频率 Hz） |
| POST | /api/flight-logs/import | 仅接受标准 `.ulg` 文件，Content-Type: application/octet-stream，X-Log-Name 为 URL 编码文件名（拒绝 `.jsonl`） |
| GET | /api/flight-logs/{id} | 单日志元数据 |
| GET | /api/flight-logs/{id}/verify | 校验原始 `.ulg` 文件大小与 SHA-256 |
| GET | /api/flight-logs/{id}/raw | 下载原始 `.ulg` 文件（返回 `Content-Disposition: attachment` 安全化可读文件名） |
| GET | /api/flight-logs/{id}/series | 重复 field 参数、start/end（相对秒）、limit（0=完整精度无降采样，或 2–200000）、`format=csv` / `format=json` / `format=ulg`（均返回 `Content-Disposition: attachment` 附件头；缺省返回内联 JSON） |
| GET | /api/diagnostics/events | 最近 500 条结构化档案事件 |

在线记录与分析全面统一为 PX4 ULog v1 二进制格式（`.ulg`），不再以 JSONL 作为中间存储。SkySentinel 权威自定义主题（`ss_motion`、`ss_odom`、`ss_imu`、`ss_gt_pose`、`ss_lio_world`、`ss_exploration`、`ss_map_handover`、`ss_mission`、`ss_perception`、`ss_plan`、`ss_plan_waypoint`）保留双精度 `double` 与原生 ROS 坐标系；语义一致的 PX4 兼容主题（`vehicle_attitude`、`vehicle_local_position`、`sensor_combined`、`vehicle_odometry`、`trajectory_setpoint`、`vehicle_status`）显式转换至 NED/FRD 并通过 `ss_synthetic_px4_topics=1` 标记，缺失字段填 `NaN`，不伪造 `actuator_motors`/`battery_status` 等未采集数据。离散事件同步写入标准 ULog `'L'`（LOG）记录。

series 返回 format、source、time_domain、duration_s、channels（name、frame_id、unit、samples、sample_rate_hz、points、statistics、downsampled）及范围内去重后的事件列表（含可读中文 `summary` 摘要）。统计基于范围内有效原始样本；RMS 表示单通道均方根；选择两个已知且相同坐标系和单位的通道后，可增加 compare_tolerance（0–0.5 秒，开区间下限）计算最近时间配对 RMSE，返回匹配数和最大时间差。角度误差使用 ±π 环绕。单次最多 16 通道、单卷默认 `96 MiB` 自动分卷（硬上限 `128 MiB`）；巡检/航线/探索活动结束时即时分段封存归档至 SQLite，无需停止仿真；CSV/JSON 导出默认 `limit=0` 完整双精度输出；处理器忙时明确拒绝。损坏文件在已完整收到后保留并索引为 FAILED。

实时 state.sources.<key> 新增可空 receive_hz，以至少 1 s 的 Gateway 接收计数窗口计算；age_s 为最后接收后经过的单调时间，二者不代表端到端通信延迟。历史回放只访问分析 API，依旧采用既有 loopback REST/SSE 与控制门禁。
