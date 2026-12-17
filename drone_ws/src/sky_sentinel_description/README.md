# `sky_sentinel_description`

## 1. 模块职责

`sky_sentinel_description` 是 SkySentinel 无人机本体结构与传感器外参的**唯一权威描述包**，提供 `iris_mid360` 的 URDF/Xacro 描述、传感器外参 YAML 以及 `robot_state_publisher` 静态 TF 启动入口。

## 2. 在系统中的位置

独立基础描述包，为 Gazebo 仿真、RViz2 机器人模型显示与 `sky_sentinel_mission` 统一启动提供标准 TF 树。

## 3. 内部目录结构

```text
sky_sentinel_description/
├── config/sensor_extrinsics.yaml       # IMU、Mid-360 LiDAR、相机外参权威配置
├── launch/robot_description.launch.py  # robot_state_publisher 启动入口
├── urdf/
│   ├── iris_mid360.urdf.xacro          # 主 Xacro 描述源
│   └── iris_mid360.urdf                # 生成的静态 URDF
└── THIRD_PARTY_LICENSES.md             # 第三方模型/素材许可声明
```

## 4. 对外接口

- **Launch**：`ros2 launch sky_sentinel_description robot_description.launch.py`
- **TF**：发布 `base_link` 到 `imu_link`、`livox_frame`、`camera_link` 等静态变换。

## 5. 依赖关系

- 仅依赖 `robot_state_publisher`、`xacro` 等标准 ROS 2 描述工具，无业务包依赖。

## 6. 独立构建与测试

```bash
colcon build --packages-select sky_sentinel_description
python3 -m pytest -q tests/assets/test_model_assets.py
```
