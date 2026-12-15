# SkySentinel M2-R1 验收记录

**整体 BLOCKED，暂不建议进入 M3。** 固定地图回归、真实传感器插柱重规划和干净构建都有实测证据。未知区域覆盖随探索变化，仍有未归因的点云偏差。局部恢复只验证了候选路径，未验证持续运动中的执行效果。

## 分层验收

|证据层级|项目|结论|依据|
|---|---|---|---|
|静态|Underlay 和几何来源|STATIC VERIFIED|旧工程挂载 rw=false，模型、偏移、索引及三态审查见[几何报告](M2_R1_geometry_report.md)|
|构建|空目录编译|PASS|[两轮独立检出](M2_R1_clean_checkout_report.md)，最终代码 c0fc23e|
|单元|M1、M0.6.2、M2、M2-R1|PASS|分别 12、27、2、2 项，含禁用控制、UNKNOWN 穿越、取消、旧到达回执、盒和圆柱|
|离线|M2 原八项|PASS|[原图复测](m2r1/regression.json)、[最终新图](m2r1/aligned_scenarios.json)、[干净检出新图](m2r1/clean_scenarios.json) 分别 8/8|
|离线|中间采集地图|FAIL|[2/8](m2r1/corrected_scenarios.json)，六组无法通过端点检查，保留拒绝|
|离线|路线净空|PASS|[两图 20 组独立三态复核](m2r1/voxel_segments.json)，[世界碰撞面](m2r1/aligned_geometry.json)|
|离线|原 APF 正面、狭窄、多障碍|FAIL|120 步未到达，偏置柱到达|
|离线|有界局部恢复|PASS|[4 组可用路径，封闭拒绝](M2_R1_apf_report.md)，未计作 APF 到达|
|实时|干净检出 M1|PASS|[40.1 s 终态](m2r1/clean_final.json)，隔离正常，按时长结束，未宣称探索完成|
|实时|插柱 01、02、race|FAIL|[01](m2r1/01/events.jsonl) 入口失败、[02](m2r1/02/events.jsonl) 未通过扫掠、[race](m2r1/race/events.jsonl) 最终无有效路径，旧版拒收有效|
|实时|插柱 03、final、checked|PASS|[实时报告](M2_R1_realtime_report.md)，最后一轮以实际 APF 建议为决策输入|
|综合|整图几何误差及跨轨迹一致性|BLOCKED|偏差尚无全局上界，观测范围有限|
|范围外|跟随绕行路径、移动障碍反复出现和消失、飞控闭环|NOT RUN|传感器架静止插柱，不连接 PX4|

原八项为 simple、branch、low_endpoint、vertical、unreachable、waypoints、local_detour、obstruction。两项是拒绝用例。正面柱在原判据下允许全局恢复。最终图 simple、branch、vertical 路长 2.135、6.878、3.301 m，重规划 3.735 m。多航点按端点回放确认位置和 yaw。轨迹净空合格不证明实际到达。

## 十项结论

1. 基线超过 1 m 的 5295 个碰撞面离群格中，5294 个最近的视觉模型是无碰撞顶棚。另有运动学模型原点与 IMU 原点混用 2 cm 的问题。
2. 最终图到 Visual 表面的中位、P95、最大值为 0.045、0.195、1.195 m。到 Collision 的 P95 为 2.090 m。两指标测量对象不同，跨轮轨迹不同。
3. 原 APF 在正面柱前的 X 吸引与反向分量约为 +0.587729 和 −0.587739，末端速度趋零。[向量记录](m2r1/forces.json)
4. 局部有解组从原积分到达 1/4，扩展为 1 条到达轨迹和 3 条可行恢复候选。有限枚举，没有承诺任意布局收敛。原积分、局部候选和全局重规划分开记录。
5. Gazebo 实体有实际碰撞，原生 Mid-360 在生成请求后 0.212 s 命中。注册云和代价云同一仿真戳 4.712 s。
6. 真实 ROS 进程在 0.854 s 请求、0.939 s 接受首版新路。实测 APF 建议加直达段未通过，原管理器重发目标。未运行多步闭环局部恢复。
7. 旧路在 0.317 s 撤销并发空路径，revision 0 迟到应答被拒。六版替代路径均通过独立复核，最小下界 0.084 m。[事件](m2r1/checked/events.jsonl) · [逐段证据](m2r1/checked/geometry.json)
8. M1 可在现有 Underlay 与空 Overlay 中复现。M2 离线规划也已在相同干净检出中验证。
9. 复用原 26 邻域分层 A*、局部代价体与 APF、去抖重规划管理器。Overlay 负责地图交接、单次膨胀、逐段复核、候选恢复、版本撤销与审计。未修改旧工程。旧工程根目录无统一 Git 元数据，无法给出根仓库 diff。
10. 暂缓 M3。建议下一轮用同一轨迹对齐传感器真实位姿与采样时间，补查剩余离群点并重复验证起点覆盖，再验证运动学驱动实际跟随局部候选及遇到第二次更新时撤销。

## 版本、复验与证据

基线 main@c5ed273。c42971a 纳入 M1 依赖，e9820fb 增加几何对照，60b9699 加入有界恢复，af84cbb 实现跨进程版本管理，0614f54 补直达扫掠，e28c7d2 对齐运动学外参，c0fc23e 复核 APF 与返还路径。报告及独立 KD 树检查另行本地提交。未推送。

在 skysentinel-dev 的 /workspace/SkySentinel 运行 scripts/build.sh --packages-select sky_sentinel_exploration sky_sentinel_world，另开干净 shell 加载 scripts/env.sh，选择独立 ROS_DOMAIN_ID 和 localhost。按几何报告编译 reader 后执行以下验证。实时运行前确认无其他仿真和控制端点。首尾核查限三个指定 PX4 输入。域 88 的 waypoint_generator 和 traj_server、域 89 的 octomap_server 在主入口退出后仍在运行，已核实 PID 和域并定向停止。启动器退出码不能代替检查终态及进程清单。

```bash
for suite in m1 m062 m2 m2r1
do
  python3 -m unittest discover -s tests/"$suite"
done
python3 scripts/m2/scenarios.py docs/validation/m2/tunnel.bt /tmp/baseline.json --reader /tmp/r1reader
python3 scripts/m2r1/evaluate_apf.py /tmp/apf.json
python3 scripts/m2r1/check_voxels.py
```

[原路线截图](m2r1/original.png) · [替代路线截图](m2r1/replan.png) · [03 轮完整 RViz2 演示](m2r1/live03.mp4)。原始进程输出保留在本机 logs/r1-live-*，入库数据包含失败轮、各版路径、事件、统计及录像。未改既有 CHANGELOG 工作树内容，本文件记录本轮变更。
