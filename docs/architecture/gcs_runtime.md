# GCS-1 运行架构

架构：ROS 2 反馈 -> Local rclpy Gateway（OBSERVE_ONLY） -> gcs.state.v1（REST /api/state + SSE /events） -> frontend 三工作区。

Gateway 只订阅真实反馈：/sky_sentinel/motion/status、/Odometry、/cloud_registered、相机元数据、/sky_sentinel/mission/summary 与 /clock。它不创建 publisher，不订阅或发布 /fmu/in/*，不会调用 /set_entity_state。每条来源包含 ROS 时间、坐标系、接收时刻和时效。

当前实现保持本地 loopback，启动命令为 ./apps/ground_station/run_gateway.sh，端口默认 127.0.0.1:8765。前端通过 Gateway 提供的静态文件和 SSE 更新，不直接访问 ROS。
