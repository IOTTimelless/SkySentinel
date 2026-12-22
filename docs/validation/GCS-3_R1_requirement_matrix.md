# GCS-3-R1 需求矩阵

日期：2026-12-22
运行实例：`logs/gcs3_r1_runtime2`；后端：KINEMATIC；ROS_DOMAIN_ID：77
安全边界：未启动 PX4、未 ARM、未进入 Offboard、未向 `/fmu/in/*` 发布控制消息。

状态枚举：`IMPLEMENTED_AND_VERIFIED`、`IMPLEMENTED_NOT_VERIFIED`、`PARTIALLY_IMPLEMENTED`、`NOT_IMPLEMENTED`、`BLOCKED`。

| 需求 | 状态 | 当前证据与边界 |
|---|---|---|
| 真实 Gazebo RGB 接入 | IMPLEMENTED_AND_VERIFIED | `/drone/camera/image_raw`、`camera_link`、`rgb8`；Gateway `/api/health` 在线采样 60/60 次，但其中 6 次超过 2 s 新鲜度门限。 |
| 浏览器实时相机 | IMPLEMENTED_NOT_VERIFIED | 前端已使用 Gateway `/api/camera/frame`；容器端口未映射到宿主，未取得真实浏览器会话证据。 |
| 手动拍照 | IMPLEMENTED_AND_VERIFIED | `/api/payload/capture` 真实调用成功，JPG 62,722 bytes，SHA-256 内容寻址，`integrity_scan` 无问题。 |
| 连续录像 | IMPLEMENTED_AND_VERIFIED | 真实帧写入 MP4，OpenCV 可打开，10 fps/10 frames/1 s 文件；`ffprobe` 未安装，未伪造其输出。 |
| 原始图像与标注图像归档 | IMPLEMENTED_AND_VERIFIED | T1/T2 采集各产生 raw 与 annotated asset；SQLite `media_assets` 记录 kind、hash、ROS time、frame。 |
| T1/T2 真实视觉识别 | BLOCKED | 服务使用真实 RGB，但启动位姿不在设备视野，T1/T2 均返回 `NOT_DETECTED`/`success=false`；没有合格的设备视角运动证据，不能宣称识别通过。 |
| 自动 T2→T1 任务 | BLOCKED | 浏览器创建和机器人服务均可调用，但真实任务被 Navigation 以 `endpoint outside safe volume` 拒绝；当前地图在启动位姿扫掠球体净空为负。 |
| 到达、观测、自动采集、下一目标、返航、报告 | BLOCKED | 依赖上项运动任务；本轮未将失败任务伪装成闭环。失败任务已归档并生成 HTML/JSON 报告。 |
| 异常检测与人工复核 | PARTIALLY_IMPLEMENTED | `NOT_DETECTED` 被归档为 FAILED；人工复核 API 已验证，写入 `review_records`。真实 ABNORMAL 设备样本未取得。 |
| 相机断流/恢复 | PARTIALLY_IMPLEMENTED | 60 s 采样发现 6 个 stale 样本，恢复后在线；未进行独立进程断流注入。 |
| Gateway 断开/重启/历史恢复 | IMPLEMENTED_AND_VERIFIED | 精确重启 Gateway 后 SQLite 任务、媒体与完整性结果恢复。 |
| 媒体缺失/哈希错误/重复归档 | IMPLEMENTED_AND_VERIFIED | 单元测试覆盖缺失、哈希篡改、重复媒体和重复检测幂等。 |
| 三轮完整自动巡检 | BLOCKED | 地图安全净空阻塞，未运行三轮。 |
| GCS-2 回归 | IMPLEMENTED_AND_VERIFIED | 容器内 `tests/phase2`：6/6 PASS；不等同于本轮真实多目标运动通过。 |
| 控制权限隔离 | IMPLEMENTED_AND_VERIFIED | OBSERVE_ONLY 临时 Gateway 的 HOVER 请求被拒绝；本轮无 `/fmu/in/*` 话题。 |
| PX4 SITL/真实飞行 | NOT_IMPLEMENTED_IN_SCOPE | GCS-3-R1 只允许 KINEMATIC；不将 KINEMATIC 结果描述为飞行验收。 |

## 结论

GCS-3-R1 当前为 **BLOCKED**。载荷采集、媒体归档、结果失败语义、Gateway 重启恢复和基础权限门禁已具备真实证据；设备视角运动、自动多目标闭环、三轮任务和真实浏览器验收仍未通过。最小修复是提供与 KINEMATIC 启动位姿一致、经扫掠球体净空校核的地图快照，并重新运行 T2→T1 任务。

## GCS-3-R3 覆盖增量

| 需求 | R3 状态 | 证据与边界 |
|---|---|---|
| 浏览器实时事件流 | IMPLEMENTED_AND_VERIFIED | 10 分钟收到 2271 个 SSE 事件，最大间隔 0.587 s，见 `GCS-3_R3_event_stream_analysis.md`。 |
| 浏览器断开/恢复 | IMPLEMENTED_AND_VERIFIED | 代理停止后页面显示 `OFFLINE/N/A`，恢复后重新显示 KINEMATIC、位姿、点云和 RGB。 |
| 浏览器创建 T2→T1 自动任务 | IMPLEMENTED_AND_VERIFIED | Mission `gcs2_93a9f99a1d074e178fbda2d8429b3b27`，T2/T1 完成并返航。 |
| 历史档案浏览 | IMPLEMENTED_AND_VERIFIED | 浏览器读取任务详情，T2/T1 显示 `COMPLETED · NORMAL · 0.95`。 |
| 运动期间 RGB 专项采样 | IMPLEMENTED_AND_VERIFIED | `rgb_motion_120s.csv` 记录 120 个 1 Hz 样本，真实位姿从 x=4.0..14.82 m、y=12.88..22.05 m 变化，最大速度 0.40 m/s，相机 120/120 在线。该轮任务因 `path_timeout:45.0s` 失败，失败不计作巡检成功。 |
| 录像期间 RGB 专项采样 | IMPLEMENTED_AND_VERIFIED | 浏览器开始/停止录像闭环，`sse_recording_120s_summary.json` 记录 120.10 s、467 events、最大间隔 0.523 s；SQLite 最新 MP4 duration 140.19 s、3,009,652 bytes。 |
| 真实异常识别 | IMPLEMENTED_AND_VERIFIED | `gcs2_f039ee354b2e4786948c123ee1410cdf` 和 `gcs2_a08c9752113a418183831a9d2361d920` 的 T2 为 `ABNORMAL/VALVE_LEAK`，真实 RGB 证据 `leak_blue_px=2522, blobs=2`。 |
| 浏览器人工复核 | IMPLEMENTED_AND_VERIFIED | 浏览器提交 T2 `ACCEPT`，review `review_c556235a14c24dca8093015191f52a70`，Gateway 重启后仍可查询。 |
| 浏览器报告查看/导出 | IMPLEMENTED_AND_VERIFIED | 成功任务详情点击“生成巡检报告”后出现 HTML/JSON 链接，报告路由可由浏览器访问。 |
| Mission 级标注图归档修复 | IMPLEMENTED_AND_VERIFIED | 修复后失败任务 `gcs2_8e658216c5bc4656a333e703eb4e5862` 的已完成 T1 记录同时存在 `raw_image` 和 `annotated_image` 两个媒体资产，证明真实 Perception 回调归档路径生效。 |

R3 完成后，结合 R2 的三轮 T2→T1 自动巡检通过证据，GCS-3 在 KINEMATIC 仿真范围内关闭为 **PASS**。R3 的两次失败运行（`endpoint outside safe volume`、`path_timeout:45.0s`）均保留为失败记录，没有被计入成功任务。PX4 SITL、ARM、Offboard 和真实飞行仍不属于本阶段验收。
