# SkySentinel M4 — 工业设备视觉感知系统架构文档

> **历史阶段文档**：本文记录 M4 阶段 `sky_sentinel_perception` 模块设计；当前总体架构唯一入口见 [`overview.md`](overview.md)。

## 1. 模块定位与系统边界

`sky_sentinel_perception` 是 SkySentinel 架构中负责工业设备图像采集适配、图像质量门禁、设备视觉检测、专有状态识别、异常业务诊断与 RViz2 可视化输出的正式 ROS 2 Package。

- **类型化接口包**：`sky_sentinel_msgs`（`ImageQuality.msg`, `DeviceDetection.msg`, `PerceptionResult.msg`, `InspectDevice.srv`），彻底避免 JSON 字符串 Topic 作为正式模块通信协议。
- **Ground Truth 严格隔离**：运行时感知链路**绝不读取** `/sky_sentinel/gt/*`、`anomaly_ground_truth.yaml`、`inspection_targets.yaml` 或 Gazebo Model Name；`InspectDevice.srv` 中的 `device_id` 仅作为上层任务关联元数据透传，不参与任何视觉推理决策（已由单元测试 `test_gt_strict_isolation_in_perception_source` 与 `test_device_id_never_influences_inference` 强制验证）。

## 2. 模块架构与数据流

```mermaid
flowchart LR
  CAM["Gazebo iris_mid360 Camera<br/>/drone/camera/image_raw<br/>/drone/camera/camera_info"] --> CA["CameraAdapter<br/>(帧新鲜度/时间戳/可选复用 /camera/capture)"]
  CA --> IQ["ImageQualityAssessor<br/>(清晰度/亮度/过欠曝/遮挡/分辨率)"]
  IQ -->|不合格| REJ["IMAGE_QUALITY_LOW<br/>拒绝强行识别"]
  IQ -->|合格| DET["EquipmentDetector<br/>(阀门镂空橙轮 / 距离变换白圆表盘 / 机柜发光指示灯)"]
  DET -->|未检出| UNK["UNKNOWN / NOT_DETECTED"]
  DET -->|检出 ROI| SR["EquipmentStateRecognizer<br/>(阀门泄漏 / 表盘指针读数 / 机柜开门与红绿灯)"]
  SR --> AD["AnomalyDiagnoser<br/>(区分视觉告警与业务诊断)"]
  REJ & UNK & AD --> RM["PerceptionResultManager<br/>(原图/标注图/JSON证据落盘)"]
  RM --> PUB1["/sky_sentinel/perception/result<br/>(sky_sentinel_msgs/PerceptionResult)"]
  RM --> PUB2["/sky_sentinel/perception/annotated_image<br/>(sensor_msgs/Image)"]
  RM --> PUB3["/sky_sentinel/perception/markers<br/>(visualization_msgs/MarkerArray)"]
```

## 3. 核心模块清单

| 文件 | 核心类 / 职责 |
|---|---|
| `sky_sentinel_perception/image_quality.py` | `ImageQualityAssessor`：Laplacian 清晰度、亮度均值、过/欠曝像素比、中心梯度遮挡比、分辨率检查 |
| `sky_sentinel_perception/equipment_detector.py` | `EquipmentDetector`：多线索视觉检测（阀门镂空橙色手轮、距离变换+外环对比度白色压力表盘、发光红/绿状态灯电气柜） |
| `sky_sentinel_perception/state_recognizer.py` | `EquipmentStateRecognizer`：按设备类型专用识别（阀门手轮下方蓝色自发光泄漏点、压力表红针极角转 0–10 MPa 读数、电气柜红/绿灯与开门内部橙色按钮） |
| `sky_sentinel_perception/anomaly_detector.py` | `AnomalyDiagnoser`：分层输出 `NORMAL` / `ANOMALY_SUSPECTED` / `UNKNOWN` / `NEEDS_REINSPECTION` / `IMAGE_QUALITY_LOW` |
| `sky_sentinel_perception/camera_adapter.py` | `CameraAdapter`：订阅真实 Gazebo 相机话题与 `CameraInfo`，支持帧超时保护与可选复用 Underlay `/camera/capture` |
| `sky_sentinel_perception/result_manager.py` | `PerceptionResultManager`：保存原图/标注图/JSON 证据，构造类型化 ROS 2 消息与 RViz2 `MarkerArray` |
| `sky_sentinel_perception/perception_node.py` | `SkySentinelPerceptionNode`：加载 `config/perception_default.yaml`，提供 `/sky_sentinel/perception/inspect_device` 服务 |

## 4. 场景设备与异常标签真实定义（源码核实）

经核实 `sky_sentinel_world/config/inspection_targets.yaml`、`anomaly_ground_truth.yaml` 与 `scripts/generate_assets.py`，当前工业管廊共有 **6 台设备（T1–T6）**，涵盖 **3 类工业设备 × 2 种状态**（共 6 个可切换状态位，而非 6 种不同故障模型）：

| 设备类型 | 场景实例 | 正常外观 | 异常外观与诊断标签 |
|---|---|---|---|
| `valve`（阀门） | T1, T2 | 橙色手轮 + 钢制管段，无泄漏标记 | `VALVE_LEAK`：手轮下方出现蓝色自发光泄漏标记（`marker_0..2`） |
| `gauge`（压力表） | T3, T4 | 白色圆盘 + 红指针位于 `-45°`（3.33 MPa） | `GAUGE_OVERPRESSURE`：红指针偏转至 `95°`（8.52 MPa ≥ 8.0 MPa 超限区） |
| `cabinet`（电气柜） | T5, T6 | 柜门关闭 `0°`，绿灯亮、红灯灭 | `CABINET_DOOR_OPEN_AND_ALARM`：柜门开启 `65°` 露出内部控制面板/按钮且红灯亮、绿灯灭（亦支持单独识别 `CABINET_DOOR_OPEN` 与 `CABINET_RED_ALARM`） |
