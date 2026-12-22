# GCS-3 巡检载荷、视觉识别、数据管理与档案闭环验收报告

日期：2026-12-22
本轮：GCS-3-R1 真实运行复验
运行后端：KINEMATIC；PX4 SITL/真实飞行：未运行

## 总结

本轮完成了真实 Gazebo RGB、拍照、连续录像、Perception 服务调用、原始/标注媒体归档、SQLite 持久化、哈希完整性、人工复核、报告生成和 Gateway 重启恢复。真实 T1/T2 设备识别与自动多目标巡检未通过：设备不在启动视野，且所用地图快照对启动位姿的扫掠球体净空为负，Navigation 明确拒绝路径。因此本里程碑状态为 **BLOCKED**，没有将服务接受或单元测试结果写成巡检成功。

逐项矩阵见 [GCS-3_R1_requirement_matrix.md](GCS-3_R1_requirement_matrix.md)，运行证据见 [GCS-3_R1_final_validation.md](GCS-3_R1_final_validation.md)。

## 已交付实现

- `ArchiveStore` 使用 SQLite 记录任务、巡检、媒体、检测、复核和事件；媒体按 SHA-256 内容寻址，重复写入和重复检测幂等。
- Gateway 使用真实 `/drone/camera/image_raw`，提供拍照、录像开始/停止、识别、档案查询、人工复核和报告接口。
- 识别结果只有在 `DETECTED` 且诊断状态为 `NORMAL` 或 `ANOMALY_SUSPECTED` 时才算成功；`NOT_DETECTED`/低质量结果归档为 `FAILED`。
- 前端保留飞行台、任务规划、巡检档案三个工作区，补充按设备拍照识别、历史任务详情、raw/annotated 图片查看和人工复核入口。
- Gateway 任务启动时建立 `MissionRecord`，收到终态摘要后结束记录；重启后从 SQLite 恢复历史数据。

## 验证结果

| 类别 | 结果 |
|---|---|
| 真实 ROS/Gazebo 运行 | PASS（KINEMATIC 进程链路在线） |
| 60 秒状态采样 | PARTIAL（相机 54/60 在线，其余源 60/60） |
| 拍照、录像、媒体完整性 | PASS |
| T1/T2 真实识别 | BLOCKED（NOT_DETECTED，当前视野不含设备） |
| 自动 T2→T1 运动闭环 | BLOCKED（地图净空拒绝） |
| Gateway 重启和档案恢复 | PASS |
| OBSERVE_ONLY 权限隔离 | PASS |
| GCS/Phase 2 单元回归 | PASS（3/3、6/6） |
| 浏览器视觉验收 | NOT RUN（容器 8765 未映射） |
| PX4 SITL/真实飞行 | OUT OF SCOPE |

## 阻塞与后续

最小修复是提供与 KINEMATIC 启动位姿和世界锚点一致、通过扫掠球体净空校核的 OctoMap 快照；随后在同一连续实例中重新执行设备观察位姿、T2→T1、暂停/恢复/取消、返航、三轮任务和浏览器验收。当前报告保留失败结果和相机 stale 证据，不降低标准、不使用 Mock 冒充实时闭环。

GCS-3-R2 已修复 R1 的地图选择错误并完成三轮 KINEMATIC T2→T1 自动巡检。GCS-3-R3 完成浏览器 SSE 10 分钟稳定性、浏览器断开恢复、真实浏览器 T2→T1 自动巡检、T2 异常识别、T1 正常识别、人工复核、报告访问、录像归档和动态 RGB 采样。结合历史通过基线，GCS-3 在 KINEMATIC 仿真范围内关闭为 **PASS**。本轮额外失败运行已保留，未被计入成功结果。详见 `GCS-3_R3_event_stream_analysis.md` 与 `GCS-3_R3_final_validation.md`。
