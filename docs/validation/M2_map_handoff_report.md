# M2 地图交接

**PASS**：M1 工业 Gazebo 探索期间，从真实仿真传感器同步构造独立 OcTree、二进制保存、使用 liboctomap 重载，并保留三态。**BLOCKED**：全场景几何一致性尚未验收。

本轮在原有 skysentinel-dev 中使用独立 DDS domain 73、localhost 和 Gazebo 端口 11473，M1 gazebo_kinematic 运行 75 s。采样统计、控制隔离见 [exploration.json](m2/exploration.json)。地图截取于仿真 74.2 s。FUEL 消费注册点云；另一个 octomap_server 从同一 Mid-360 原始 PointCloud2 和采样时刻的 TF 进行射线更新，射线原点是传感器。此方案重新从观测估计占据，不复制 FUEL 内存中的概率、ESDF、膨胀层，因而不承诺两种地图逐格相等。启动时发现早于 TF 缓存的消息被过滤。

地图帧 camera_init，世界锚点 (4,14,0.055)，yaw=0。进入树的点不再应用世界偏移；仅在世界几何对照时加一次锚点。地图边界为原点 (-3.45,-5.25,0) 加上 (130,118,31) 个 0.15 m 格，对应右开上界 (16.05,12.45,4.65)。域内 204484 个 FREE、36881 个 OCCUPIED、234175 个 UNKNOWN；域外一律拒绝。位置、源文件指纹、时间及版本随 [地图元数据](m2/tunnel.json) 保存。M1 本地源码无独立已提交版本。

从世界文件的 83 个碰撞体提取保守包围盒，检查已知占据中心与最近表面的距离，中位 0.075 m，P95 2.024 m。GPU ray 可看到视觉几何，包围盒不等于原始表面；运动学节点以指令位姿生成 TF，Gazebo 模型异步移动。M1 设定传感器偏移 0.14 m，而传感器 link 相对模型原点 z 为 0.16 m。两者均应通过静止标定和平移/旋转时的 Gazebo 传感器真值单独核对，现有统计无法将长尾归因于任何一种原因。此图适用于已检查的路径实验，尚不足以认证全图。

复现采集时，在容器中 source scripts/env.sh，随后设置 ROS_DOMAIN_ID=73、ROS_LOCALHOST_ONLY=1、GAZEBO_MASTER_URI=http://127.0.0.1:11473。在相同环境下并行运行以下三个入口，保存到新文件。

```bash
ros2 run octomap_server octomap_server_node --ros-args -p frame_id:=camera_init -p base_frame_id:=body -p use_sim_time:=true -p resolution:=0.15 -p sensor_model.max_range:=5.0 -r cloud_in:=/livox/lidar/pointcloud
python3 scripts/m1_mode_a_start.py --mode gazebo_kinematic --duration-s 75
python3 scripts/m2/capture.py /tmp/new_tunnel.bt --wait 76
```
