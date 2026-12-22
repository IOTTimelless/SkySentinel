# GCS-3 能力审计（实施前基线）

审计范围：SkySentinel Overlay 当前 checkout，Underlay 未修改。结论只代表源码和既有报告能够证明的能力；未运行的实时链路标为 `NOT RUN`。

## 现有资源

| 能力 | 实际位置 | 当前结论 | GCS-3 处理 |
|---|---|---|---|
| 相机输入 | `sky_sentinel_perception/ros_interface/camera_adapter.py`、`/drone/camera/image_raw` | 已订阅真实 ROS `sensor_msgs/Image`，有 2 秒新鲜度门禁 | 复用，增加拍照/录像媒体写入 |
| 相机标定 | `/drone/camera/camera_info` | 已缓存 `CameraInfo`，但 Gateway 只暴露部分字段 | 记录 frame、分辨率、ROS 时间和来源 |
| 设备检测 | `core/equipment_detector.py`、`application/pipeline.py` | OpenCV 颜色/几何检测 valve、gauge、cabinet；不依赖 GT | 复用，不把目标 ID 当作识别结果 |
| 状态/异常 | `core/state_recognizer.py`、`core/anomaly_detector.py` | 仪表读数、阀门泄漏标记、柜门/指示灯等有真实图像依据的规则 | 复用并保存 `DetectionResult` |
| ROS 感知服务 | `SkySentinelPerceptionNode`，`/sky_sentinel/perception/inspect_device` | 可对最新真实图像执行一次检测并发布 `PerceptionResult` | Gateway payload adapter 调用并持久化 |
| 结果图片 | `ros_interface/result_manager.py` | 可写 raw/annotated JPG 与 JSON，但无 SQLite、哈希、幂等和恢复扫描 | 统一接入 archive store |
| 任务生命周期 | `sky_sentinel_mission/application/inspection_executor.py` | 已有导航、到达、拍摄/感知回调模型；GCS-2 `navigation_only` 只记录到达 | GCS-3 以薄适配方式写入档案，保持 Mission→Navigation→Motion |
| Gateway | `apps/ground_station/gateway/gateway.py` | 已有真实 ROS 状态、轨迹、点云、相机帧和任务接口；相机仅内存缓存 | 增加 payload/archive REST，不发布 `/fmu/in/*` |
| 前端 | `apps/ground_station/frontend/` | 三工作区、真实 Gateway 状态、RGB canvas 已存在 | 增加载荷控制、档案列表、结果/复核入口 |
| T1/T2 模型 | `sky_sentinel_world/models/industrial_valve_{normal,leak}`；`config/inspection_targets.yaml` | T1 正常阀门，T2 泄漏标记阀门；M0.3/M4 报告有模型和视觉证据 | 运行时必须以图像检测输出为准，GT 只做离线评价 |

## 时间与数据边界

每个媒体和结果记录同时保存：ROS 仿真时间（消息 header stamp）、UTC wall time（ISO-8601）、接收单调时间（用于新鲜度/延迟）。`/clock` 只作为仿真时钟来源，不替代 UTC。Ground Truth 不进入拍照、识别、归档或控制链路。

## 已知缺口

1. 现有 Gateway 没有持久化目录和恢复扫描；重启会丢失内存中的 camera frame 状态。
2. 现有 Mission 报告不是统一的 `MissionRecord/InspectionRecord/MediaAsset/ReviewRecord/EventRecord` 档案。
3. 现有 UI 没有真实载荷操作、人工复核和报告导出页面。
4. 真实 Gazebo RGB 流、视频持续写入、断流/恢复和重启恢复需要本轮重新运行验证，不能用历史静态图片代替。

## 实施边界

本轮只在 SkySentinel Overlay 增加 archive/payload 业务；不修改 `/data/workspace/mid360-uav-sim`，不接入 PX4 控制，不改变 `OBSERVE_ONLY` 门禁，不把 KINEMATIC 结果描述为动力学飞行。
