# GCS-1 只读监控验收协议

本协议覆盖本地 Web frontend、Python rclpy Gateway 和版本化 gcs.state.v1 DTO。默认模式为 OBSERVE_ONLY，不创建 /fmu/in/* 发布者、不调用 Gazebo 状态修改服务、不连接真实飞控。

## 数据源

Gateway 订阅 /sky_sentinel/motion/status、/Odometry、/cloud_registered、/drone/camera/image_raw、/drone/camera/camera_info、/sky_sentinel/mission/summary 和 /clock。每个来源输出 ROS 时间、frame_id、接收时间、age_s 与 online。age_s >= 2s 后页面显示 offline；从未收到的数据显示 N/A。

## 验收分级

- STATIC VERIFIED：源码、schema、禁止控制面检查通过。
- PASS：真实 ROS 2 仿真运行至少 60 秒，页面状态与抽样 ROS 消息逐项一致。
- FAIL：实际数据不一致或存在控制发布。
- NOT RUN：没有启动真实 ROS 仿真。

## 当前交付边界

本提交包含可复现的本地 Gateway 和正式页面。RGB 只在真实相机话题存在时显示已发现；前端当前展示图像能力元数据，不把占位图当作实时视频。任务规划页面保持只读，所有写操作待后续安全门禁审查。
