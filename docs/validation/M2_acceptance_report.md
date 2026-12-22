# M2 规划与避障验收

**总体 BLOCKED，等待地图几何偏差复核。** 以下结果来自同一次工业 Gazebo 运动学探索生成的地图。规划、局部积分和 RViz 回放在采集后执行。新增障碍写入地图副本和局部点云，没有在运行中的 Gazebo 内生成实体。PX4 运动为 NOT RUN。

| 用例 | 结果 | 路径长度 m | 地图净空下界 m | 规划耗时 ms |
|---|---|---:|---:|---:|
| simple 1 | PASS | 2.135 | 0.198 | 12.04 |
| branch 1 | PASS | 6.878 | 0.044 | 31.54 |
| low_endpoint 1 | PASS | 0.000 | 拒绝端点 | 0.02 |
| vertical 1 | PASS | 3.301 | 0.084 | 18.11 |
| unreachable 1 | PASS | 0.000 | 拒绝端点 | 0.03 |
| waypoints 1 | PASS | 1.085 | 0.194 | 10.76 |
| waypoints 2 | PASS | 1.156 | 0.194 | 10.98 |
| obstruction 1 | PASS | 3.788 | 0.023 | 28.40 |

最初草案从 (0,0,1.0) 出发的跨层测试为 FAIL；该端点未达到包络净空要求。low_endpoint 保留为拒绝测试；新起点 (-1,0,1.25) 到 (1.5,0,2.25) 的跨层测试为 PASS。分支用例已确认起终点直线无法通过。

原 Underlay 的 26 邻域分层 A*、APF 和去抖重规划回调都实际执行。Overlay 按占据或未知体素计算保守六层，半径 0.454 m，含格内偏移、体素半对角和段间采样余量，逐段复核接受结果。地图变动后撤销旧路线，使用同一目标重规划。航点结果保留终点 yaw（rad）；完成判定来自规划端点回放。取消及拒收过期地图结果由单测覆盖。拍照服务仅静态审查（STATIC VERIFIED）。

两个障碍回放的 APF 成功率 1/2。偏置柱局部绕行 PASS，最小扫掠净空 0.042 m。正面柱局部绕行 FAIL，120 步内未到达；应用层超时触发原重规划器，约 0.948 s 后得到同一目标的新路径。结果区分局部失败与全局恢复。两种障碍位姿、局部轨迹和失效原路径见 [逐点数据](m2/results.json)。

已验证的正例全局规划 8/8（简单、分支、跨层、两段航点、两条阻断前路线和一次重规划）。被接受路线的已知地图包络碰撞率及未知侵入率均为 0/8。多航点队列回放完成 1/1。原场景 SDF 碰撞包围盒独立复核，最小路线净空下界 0.271 m。地图几何误差长尾与实时消息链尚未关闭，不能从这些比例推出其他场景的成功率。

复用与源码位置见 [Navigation 生命周期](../architecture/navigation_lifecycle.md)。地图生成、坐标与证据限制见 [交接报告](M2_map_handoff_report.md)。[RViz 配置](../../scripts/m2/m2_planning.rviz) 与[录像](m2/planning.mp4)展示三态采样点、六层、目标朝向、局部轨迹与重规划。

在容器 /workspace/SkySentinel 下运行：

```bash
source scripts/env.sh
export ROS_DOMAIN_ID=73 ROS_LOCALHOST_ONLY=1
g++ -O2 scripts/m2/read_tree.cpp -loctomap -loctomath -o /tmp/m2_read_tree
python3 -m unittest discover -s tests/m2
python3 scripts/m2/plan.py config/maps/zone_c/tunnel.bt --start 0 0 1.5 --goal 1 0 1.5 0.5 --goal 1 1 1.75 -1.2
python3 scripts/m2/scenarios.py config/maps/zone_c/tunnel.bt /tmp/results.json
python3 scripts/m2/check_world.py /tmp/results.json config/maps/zone_c/tunnel.bt /tmp/m2_read_tree /tmp/geometry.json
rviz2 -d scripts/m2/m2_planning.rviz &
python3 scripts/m2/replay.py docs/validation/m2
```

M3 前需解决几何对齐长尾、M1 干净检出、真实实时障碍消息更新及飞行失效保护。当前障碍回放为同步适配器调用；没有验证 ROS 跨进程异步重规划或相机拍照。
