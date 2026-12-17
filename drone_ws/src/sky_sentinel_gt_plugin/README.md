# `sky_sentinel_gt_plugin`

## 1. 模块职责

`sky_sentinel_gt_plugin` 是轻量化 C++ Gazebo Classic `WorldPlugin`，直接读取 Gazebo 仿真时钟（与 ROS `/clock` 同源），以 50 Hz 发布无人机模型原点、IMU Link 与 LiDAR Link 的真值位姿。

## 2. 在系统中的位置

独立仿真评估插件包。**严格红线**：其发布的 Ground Truth 数据**只能用于离线误差评估、实验评分与 RViz2 可视化**，严禁作为定位估计、运动控制或视觉感知推理的实时输入。

## 3. 内部目录结构

```text
sky_sentinel_gt_plugin/
├── CMakeLists.txt
├── package.xml
└── src/
    └── ground_truth_plugin.cpp         # 50 Hz 仿真时间 Ground Truth WorldPlugin
```

## 4. 对外接口

- `/sky_sentinel/gt/model_pose`（`geometry_msgs/msg/PoseStamped`）
- `/sky_sentinel/gt/imu_pose`（`geometry_msgs/msg/PoseStamped`）
- `/sky_sentinel/gt/lidar_pose`（`geometry_msgs/msg/PoseStamped`）

## 5. 依赖关系

- 仅依赖 Gazebo Classic 11、ROS 2 `rclcpp` 与 `geometry_msgs`。

## 6. 独立构建与测试

```bash
colcon build --packages-select sky_sentinel_gt_plugin
python3 -m pytest -q tests/m061r2/test_gt_plugin.py
```
