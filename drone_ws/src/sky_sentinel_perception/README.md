# `sky_sentinel_perception`

## 1. 模块职责

`sky_sentinel_perception` 负责工业设备的视觉感知与异常诊断，包括：

- 复用 Underlay 相机话题与 `/camera/capture` 采集真实图像；
- 执行图像质量门禁（清晰度、亮度、过曝/欠曝、有效尺寸），不合格直接返回低质量状态；
- 检测工业设备（压力表、阀门、电控柜/指示灯等）；
- 按设备类型执行状态识别与正常/异常/未知三态判断；
- 保存原始图像、标注图像与结构化感知结果。

## 2. 在系统中的位置

由 `sky_sentinel_mission` 通过 `/sky_sentinel/perception/inspect_device` 服务调用。**严格禁止依赖 Ground Truth**，不读取任何仿真真值或 Gazebo 模型名称作为推理输入。

## 3. 内部目录结构

```text
sky_sentinel_perception/
├── config/                    # perception_default.yaml
├── launch/                    # perception.launch.py
└── sky_sentinel_perception/
    ├── core/                  # 零 ROS 依赖：models.py, image_quality.py, equipment_detector.py, state_recognizer.py, anomaly_detector.py
    ├── application/           # pipeline.py (PerceptionPipeline 端到端编排)
    └── ros_interface/         # camera_adapter.py, result_manager.py, perception_node.py
```

## 4. 核心业务流程

```text
CameraAdapter (图像采集)
  → ImageQualityAssessor (质量门禁)
  → EquipmentDetector (设备检测)
  → EquipmentStateRecognizer (状态识别)
  → AnomalyDiagnoser (异常诊断，未知时输出 UNKNOWN / NEEDS_REINSPECTION)
  → PerceptionResultManager (结果归档 + 标注图 + ROS 消息封装)
```

## 5. 对外接口

- **Executable**：`perception_node`
- **Service**：`/sky_sentinel/perception/inspect_device`（`sky_sentinel_msgs/srv/InspectDevice`）
- **Publishes**：`/sky_sentinel/perception/result`（`sky_sentinel_msgs/msg/PerceptionResult`）、RViz 标记

## 6. 依赖关系

- 依赖：`sky_sentinel_msgs`、`sensor_msgs`、`cv_bridge`、OpenCV / NumPy。
- **严禁依赖** `sky_sentinel_gt_plugin` 或任何 Ground Truth 话题。

## 7. 独立构建、启动与测试

```bash
colcon build --packages-select sky_sentinel_perception
ros2 launch sky_sentinel_perception perception.launch.py
python3 -m pytest -q tests/m4/test_perception_pipeline.py
```
