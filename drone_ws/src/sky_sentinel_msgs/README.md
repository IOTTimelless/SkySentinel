# `sky_sentinel_msgs`

## 1. 模块职责

`sky_sentinel_msgs` 定义 SkySentinel 全系统跨模块通信的正式类型化 ROS 2 消息与服务契约，消除非类型化 JSON 字符串协议。

## 2. 在系统中的位置

处于整个依赖图最底层，为 `sky_sentinel_motion`、`sky_sentinel_perception` 与 `sky_sentinel_mission` 提供稳定的接口契约。

## 3. 内部目录结构

```text
sky_sentinel_msgs/
├── msg/
│   ├── MotionStatus.msg                # 统一运动状态反馈（后端/状态机/位置/授权/中止阶段）
│   ├── ImageQuality.msg                # 图像质量评估结果
│   ├── DeviceDetection.msg             # 单设备检测框与置信度
│   ├── PerceptionResult.msg            # 单次感知综合结果与图像证据路径
│   ├── InspectionTarget.msg            # 巡检目标描述
│   ├── DeviceInspectionRecord.msg      # 单设备巡检记录
│   └── MissionSummary.msg              # 多目标巡检任务汇总
└── srv/
    ├── ExecutePath.srv                 # 向 Motion 提交版本化三维航点路径
    ├── MotionCommand.srv               # 向 Motion 发送起飞/悬停/返航/降落/中止等指令
    ├── InspectDevice.srv               # 触发 Perception 执行采集、质量门禁、识别与诊断
    └── TriggerMission.srv              # 启动/暂停/恢复/取消巡检任务
```

## 4. 依赖关系

- 仅依赖标准 ROS 2 消息（`std_msgs`、`geometry_msgs`、`builtin_interfaces`、`rosidl_default_generators`）。

## 5. 独立构建与验证

```bash
colcon build --packages-select sky_sentinel_msgs
ros2 interface package sky_sentinel_msgs
```
