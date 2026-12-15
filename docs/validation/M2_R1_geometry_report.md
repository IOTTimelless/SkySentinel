# M2-R1 地图与扫掠几何复核

**已定位主要长尾，整图可靠性仍为 BLOCKED。** 对基线 36,881 个占据中心，5,295 个距最近物理碰撞面超过 1 m，其中 5,294 个最近的渲染模型是 ceiling_modules。该模型只有 Visual，GPU 雷达可见，物理碰撞查询没有对应顶棚。改为有向盒和有限圆柱后，Collision P95 仍为 2.024 m。单纯的 AABB 近似解释不了长尾。最近表面归属是几何证据，未记录每条光线的命中实体 ID。[分模型统计与端点](m2r1/residuals.json)

## 同一尺度下的三轮观测

以下为 occupied 格中心至最近表面的绝对距离，单位 m。每格等权，仅计算占据到场景的单向距离，不能证明场景所有表面都被建图。

|采集及数据|Collision 中位 / P95 / 最大|Visual 中位 / P95 / 最大|距 Collision 超 1 m 中最近为顶棚|原八项判据|
|---|---|---|---:|---|
|[M2 基线](m2r1/geometry.json)|0.075 / 2.024 / 3.875|0.045 / 0.245 / 1.030|5294 / 5295|[8/8](m2r1/regression.json)|
|[仅运动学 TF 和注册云修正](m2r1/corrected_geometry.json)|0.150 / 2.109 / 3.877|0.045 / 0.395 / 1.045|8014 / 8036|[2/8](m2r1/corrected_scenarios.json)|
|[同时修正 FUEL 输入](m2r1/aligned_geometry.json)|0.075 / 2.090 / 3.875|0.045 / 0.195 / 1.195|5267 / 5269|[8/8](m2r1/aligned_scenarios.json)|

第二、三轮均为独立 75 s Gazebo 探索，轨迹、观测覆盖和动态 TF 的时延不同。第二轮起点 (0,0,1.5) 到最近 UNKNOWN 中心 0.390 m，分支起点 (10,2,1.5) 到最近 OCCUPIED 中心 0.630 m，净空下界分别 −0.264 和 −0.067 m，拒绝正确，任务失败仍计 FAIL。仅 low_endpoint 和 unreachable 满足原拒绝预期，不能据此确认具体拒绝原因是目标。该轮几何文件的 segments 沿用基线路径作对照。第三轮按本轮路径重新计算，静态 SDF 最小 0.406 m，发生在 branch。视觉 P95 的变化不能单独归功于 2 cm 外参修正。最大值是样本极值，跨轨迹误差上界未知。

## 坐标与占据

- 运动学 Odometry 原点随 Gazebo 模型原点，雷达相对该原点 z=0.16 m。ros_imu_link 高 0.02 m，故 IMU 到雷达为 0.14 m。e28c7d2 将运动学静态 TF、注册云和 fuel_input_bridge 都设为 0.16 m，保留 IMU 模式 0.14 m。两轮采集元数据记录当时 HEAD af84cbb 和工作树包文件哈希。构建入口为 scripts/build.sh。
- 地图为 camera_init。世界对照只施加一次 (4,14,0.055) 和 yaw=0。FUEL SDFMap 与 OctoMap 各自从观测更新，交接不复制 FUEL 膨胀格。后者读原始云和 TF，每格 0.15 m，射线最大 5 m。基线下界 (−3.45,−5.25,0)，上界 (16.05,12.45,4.65) 右开。新图下界 (−3.30,−5.10,0)，137×117×31。原点随已观测范围变化。read_tree.cpp 用下界加 (index+0.5)×分辨率访问树，逆向 floor。未发现整体半格偏移或二次锚定。
- 未知、树外和占据均禁止。六层从 1.00 到 2.25 m，步距 0.25 m，可能漏掉层间窄通道。层仅生成候选，所有线段回到三维格验证。EDT 从非 FREE 格中心计算，扣格半对角 0.129904 m、查询点偏离本格中心距离和 0.454 m 球半径。原规划器的二次半径与 margin 置零。候选失败时只收紧节点筛选。
- 机体 SDF 中 base_link 和四个转子碰撞体的局部包围盒最远角距模型原点最大 0.43395651 m，加 IMU 偏移后 0.45395651 m。外接球覆盖这些碰撞体刚体旋转，未包含跟踪误差或额外桨叶弹性形变。独立工具在各原语局部系求有符号距离，段长 L 分成 n=ceil(L/0.03) 个间隔，扣半径和 L/(2n)，采样不确定量不超过 0.015 m。盒角、内部和圆柱端盖均有单测。
- 原 0.023 m 为 obstruction 重规划的体素保守下界，含新增占据和 UNKNOWN。原 0.271 m 是 branch 在静态 SDF 的旧采样下界。新算法在同一 branch 上计入采样间隙后为 0.258 m。二者都已扣机体球。动态箱柱另在 check_live.py 中复核，不能用静态世界证明动态安全。

## 复验

在容器项目根目录加载 scripts/env.sh，使用独立 ROS 域。按 [M2 采集方法](M2_map_handoff_report.md) 另存地图。下列命令向临时目录输出，不覆盖存档。

```bash
g++ -std=c++17 scripts/m2/read_tree.cpp -loctomap -loctomath -o /tmp/r1reader
python3 scripts/m2/scenarios.py docs/validation/m2r1/aligned.bt /tmp/routes.json --reader /tmp/r1reader
python3 scripts/m2r1/geometry.py drone_ws/src/sky_sentinel_world/worlds/sky_sentinel_utility_tunnel_world.world /workspace/mid360-uav-sim/PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/iris_mid360/iris_mid360.sdf docs/validation/m2r1/aligned.bt /tmp/routes.json /tmp/segments.json
python3 scripts/m2r1/residuals.py docs/validation/m2/tunnel.bt docs/validation/m2r1/corrected.bt docs/validation/m2r1/aligned.bt
```

范围限当前平铺的 box/cylinder 世界。动态模型真值与命令 TF 未逐帧配对，运动中位姿误差和剩余墙面离群点还需同轨迹、同时间的光线命中记录。保留 [失败轮探索](m2r1/corrected_exploration.json) 和 [最终轮探索](m2r1/aligned_exploration.json)。后者覆盖报告为 37.59%，不支持全世界通行结论。

## 独立 UNKNOWN 复核

运行 `python3 scripts/m2r1/check_voxels.py`，直接从原始格值构造 UNKNOWN、OCCUPIED 与外边界格中心的 KD 树，逐采样点查最近中心，扣体素外接球、机体球和段采样余量。此处不经过规划器的 EDT 或查询点格内偏移估计，仍共享 .bt 解码和坐标原点。对出现后的仿真柱额外检查连续盒面。两图各 10 组非空路径或轨迹片段，最小下界依次为 0.126 和 0.076 m。原路线只在插柱前评估，未到达的 APF 片段只证明已走部分净空。[逐段数据](m2r1/voxel_segments.json)
