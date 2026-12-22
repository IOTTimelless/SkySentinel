# GCS-3-R1 真实运行验证记录

日期：2026-12-22
实例：`logs/gcs3_r1_runtime2`
环境：`skysentinel-dev`、SkySentinel Overlay、KINEMATIC、ROS_DOMAIN_ID=77。

## 运行链路

真实启动了 Gazebo、KINEMATIC Motion、Route Planner、Perception、Inspection Mission 和 Gateway。Gateway 报告：`mode=KINEMATIC ros=True`。运行期间没有启动 PX4，也没有发现 `/fmu/in/*` 话题。

## 60 秒数据采样

Gateway `/api/health` 每秒采样 60 次：

| 源 | 在线采样 | 序列增量 | 最大报告 age |
|---|---:|---:|---:|
| `/clock` | 60/60 | 593 | 0.107 s |
| `/Odometry` | 60/60 | 1186 | 0.104 s |
| `/sky_sentinel/motion/status` | 60/60 | 1186 | 0.104 s |
| `/drone/camera/camera_info` | 60/60 | 889 | 0.079 s |
| `/cloud_registered` | 60/60 | 197 | 0.332 s |
| `/drone/camera/image_raw` | 54/60 | 130 | 4.619 s |

相机存在间歇性 stale，不能写成全程无丢帧；Gateway 在 stale 时返回 `available=false`/清空过期状态。

## 真实载荷证据

- 拍照返回真实 `asset_id`，JPG 62,722 bytes，来源 `/drone/camera/image_raw`、`frame_id=camera_link`。
- 5 秒窗口的真实连续帧录像生成可由 OpenCV 打开的 MP4，10 fps、10 frames、文件 49,723 bytes。由于源相机帧率和仿真时钟，容器没有 `ffprobe`，报告只记录 OpenCV 实测值。
- T1、T2 请求均走真实 `/sky_sentinel/perception/inspect_device`，并分别归档 raw/annotated 图像；结果为 `NOT_DETECTED`，Gateway 返回 `success=false`，原因是设备不在当前视野。
- SQLite 重启恢复后记录：`mission_records=1`、`inspection_records=4`、`media_assets=4`、`review_records=1`，`integrity_scan=[]`。后续修复后的新检测记录已验证同一结果重复归档只保留一行。

## 任务与安全证据

浏览器等价的 Gateway 任务请求已发出，但 T2/T1 任务终态为 `FAILED`，原因：`navigation_failed: navigation_rejected:endpoint outside safe volume`。对启动位姿 `(camera_init≈0,0,1.45)` 的同一地图快照净空计算为负值，属于地图/启动包络不一致，不能通过改变验收阈值解决。

OBSERVE_ONLY 临时 Gateway 的 HOVER 请求被服务端拒绝；正常运行与故障验证均未向 `/fmu/in/*` 发布消息。Gateway 精确重启后历史 SQLite、媒体和报告仍可读取。

## 回归

容器内：

```text
tests/gcs:    3/3 PASS
tests/phase2: 6/6 PASS
engineering consistency: PASS
frontend node --check: PASS
```

这些结果分别代表档案单元测试、Phase 2 业务单元测试和工程门禁，不能替代真实多目标运动验收。

## 未完成和最小修复

真实浏览器会话未完成，因为当前容器端口 `8765` 未映射到宿主浏览器；T1/T2 识别、三轮自动巡检、暂停/恢复/取消的运动中证据、独立传感器断流注入和完整演示录像均因地图净空阻塞或环境边界未运行。下一轮应先生成/选择覆盖启动位姿的安全地图快照，重新通过扫掠球体检查，再进行一次连续 T2→T1 KINEMATIC 任务和三轮复验。
