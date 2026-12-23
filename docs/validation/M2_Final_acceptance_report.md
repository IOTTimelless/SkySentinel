# M2 Final · 运动学闭环验收
**结论：限定 A 区 Gazebo 运动学闭环通过。** [正式轮录像](m2final/demo2/rviz.mp4) · [反馈与净空](m2final/demo2/score.json)。APF 有实际跟随，未独立完成全程。

## 边界与基线

2026-12-15，main / 32ea283 起。**冻结标准（原 `M2_Final_protocol.md`，已整合）**：A 区两次静止障碍、仿真时间配对（GT 插值 ≤ `0.10 s`）、传感器位置 P95 ≤ `0.03 m` / 5m 内 Visual P95 ≤ `0.062 m` / 0.15m 体素中心 P95 ≤ `0.192 m`、扫掠半径 `0.454 m` / 步长 ≤ `0.03 m` / UNKNOWN 禁行、跟踪峰值 ≤ `0.10 m`、到达 ≤ `0.02 m`、参考速度 ≤ `0.30 m/s`。在已有 skysentinel-dev 使用 ROS 2 Humble，原工程挂载 ro；测试域 94/97、干净检出 95/98，localhost，Gazebo 端口 11494/11497/11495/11498。没有连接飞控，没有启动 Offboard 或向 FMU 输入发布。M0.6.2 只做单测；此处唯一运动源是 /planning/pos_cmd → M1 运动学驱动 → /set_entity_state。控制器检查发布者数量、GT 和点云时效，记录反馈来自 /get_entity_state，非只读回目标值。

沿用 tunnel.bt 作已知三态底图；新增占据来自 /livox/lidar/pointcloud → /cloud_registered → 原 LocalCostVolumeAPF 的 /mode_b/local_cost_points。按实测落格生成增量，不改原 bt。试验窗口围绕插入物，命中后取占据快照，只加不删；没有验证任意地点、连续移动或障碍消失。APF 轨迹由同一原算法对实测注册帧有限积分，不是在线逐拍速度伺服。第一处受阻尝试 R1 有界恢复；第二处 APF 失败后按试验策略走 GlobalReplanManager → DDS worker → 原六层 A*，即便另有局部候选也做全局接管。请求带当前位置、目标和地图版本，响应核对版本、摘要、端点、坐标系及每段净空。故意重复请求并让 worker 实算过期版本，旧包和重复包均不得覆盖活动路径。

## 同轨迹几何

[g2 指标](m2final/g2/score.json) · [配对](m2final/g2/pairs.csv) · [同轮 OctoMap](m2final/g2/scene.bt) · [原始帧校验表](m2final/g2/frames.sha256)。仅这次直行数据用于本节，未将其他轮的地图或轨迹拼入。329 原始帧，328 帧同戳注册并按仿真时刻插值配对。原始点按驱动相同隔点规则筛选 0.5–5 m，每 100 个有效点取一，26,494 对。模型 world = camera_init + (4,14,0.055) m，yaw=0；模型至雷达 +0.16 m，至 IMU +0.02 m，IMU 至雷达 +0.14 m。检查实际 mid360_link 与模型原点，偏移残差 P95 0.35 mm，最大 7.58 mm。驱动 Odometry 推算雷达与 Gazebo link 的 P95 12.59 mm，最大 14 mm。运动学驱动提供 FAST-LIO 同名接口，本轮未运行 FAST-LIO，不能外推定位精度。Gazebo 有 Get noise index not valid 警告，SDF 的 σ 仅用于预设判据。

|距离 m|Visual P95 / 最大|Collision P95 / 最大|
|---|---:|---:|
|原始点按 link GT 变换|0.01665 / 0.04016|1.83746 / 3.07740|
|注册点|0.01599 / 0.04016|1.83865 / 3.07828|
|6,473 个占据格中心|0.055 / 1.77310|1.875 / 3.05471|

三项 P95 符合冻结判据，最大值只约束这些样本。表面按 SDF 盒/圆柱局部坐标求最近距离。体素中心到边界最多相差 0.129904 m，扣半对角后非负下界 P95 1.74510 m。注册点距碰撞面超 1 m 的 5,088 点最近 Visual 全是 ceiling_modules；占据格同类 959 格中 958 格最近也是该顶棚。R1 的 5,294 是另一轮，不能直接算定位偏差。剩余最差格 world (6.025,14.075,1.780)，camera_init 格号 (13,0,11)，同戳 GT 投影在该格的原始点 5,503 个全为零向量。驱动注册过滤近距点，而 OctoMap 订阅原始流。这支持零回波污染假设，未逐条追踪建树更新，不能证明唯一因果。不可将这格强删或当作自由空间。

## 分项与回归

- [offset3](m2final/offset3/score.json)：偏置柱 camera_init XY (1.35,0.54)，截面 0.32×0.24 m。APF 触发 BLOCKED_STEP，保留前 14 点，顺序匹配 GT 最大偏差 0.000161 m，随后有界恢复到达。实际扫掠下界 0.2552 m。
- [front3](m2final/front3/score.json)：(1.17,0.03)，截面 0.32×0.32 m，APF 未独立到达，有界恢复路径实际跟随到达。实际下界 0.2576 m。两轮峰值参考偏差均为 0.014 m，终点偏差不足 0.001 m，GT 差分速度峰值分别 0.378、0.368 m/s，加速度峰值 9.70、9.96 m/s²。
- [cleansealed](m2final/cleansealed/score.json)：在目标处加入 0.32×3.0×2.8 m 障碍，局部失败，全局 endpoint outside safe volume，停在 (0.215,0.075,1.5)，保持漂移 0，未宣称到达。检验目标被封，不代表所有无路拓扑。
- [M1](m2final/m1.json)：git archive 7d28f9e 至 /tmp/final7d28f9e，空 install 构建 world、exploration 后实际探索 40 s，MAX_DURATION_REACHED，871 odom、435 云、854 局部图、49 B-spline、3,986 pos_cmd，隔离通过。属于限时冒烟，不是全区探索结束。干净检出另跑封堵；已编译 Underlay 仍是前提，实时 worker 依赖 /tmp/r1reader。
- unittest discover 分别运行 tests/m1、m062、m2、m2r1：12+27+2+2 全通过，包括 UNKNOWN、越界与扫掠。[原图](m2final/baseline3.json)与[对齐图](m2final/aligned.json)分别 8/8；[R1 KD 树](m2final/kd3.json)对原归档两组各 10 条路线最小 0.1261 / 0.0761 m；[离线 APF](m2final/apf3.json)四项有局部路线，封闭拒绝。以上独立于实时运动结果。

## 正式轮 demo2：限定场景 PASS

[完整 RViz2 录像](m2final/demo2/rviz.mp4) · [事件和参考/实际轨迹](m2final/demo2/events.jsonl) · [独立评分](m2final/demo2/score.json)。同一轮 1160×780、10 fps、628 帧、62.8 s，完整解码成功。窗口销毁时 x11grab 报连接结束，已查验 ARRIVED 尾帧。蓝为原路，红为撤销路径，绿为当前路径，黄为实际轨迹，青球为模型，灰蓝占据、白色注册云及橙色代价云。轨迹标记为可见性做厘米级 Z 分层，不参与评分。

起终点 camera_init (0,0,1.5) → (2.1,0,1.5)。先沿版本 1 运动，到 x=0.201 请求第一根柱；版本 2 实际向负 Y 绕行至 (0.199,−0.331,1.5) 时请求第二根柱。两柱 world 中心 (5.17,14.03,1.4)、(5.18,12.95,1.4)，尺寸 0.32×0.32×2.8、0.32×0.38×2.8 m。原始命中立即暂停推进，待代价格实际阻断再撤销。两次 APF 均 BLOCKED_STEP。第二次有备选绕行，按测试策略验证全局接管，不声称全局是唯一解。

|事件，相对各自生成请求的单调钟秒|首次|二次|
|---|---:|---:|
|请求时仿真秒（非相对值）|8.8|14.6|
|生成成功响应|0.046|0.116|
|原始 / 注册云首次命中|0.164 / 0.178|0.236 / 0.251|
|代价云 / 地图更新|0.351 / 0.404|0.403 / 0.453|
|失效 / 撤销|0.404 / 0.405|0.454 / 0.454|
|拒绝迟到响应|0.473|0.545|
|APF 试算结束|1.416|1.501|
|生成 / 接收|本地同步，接收 1.434|2.249 / 2.253|
|反馈移动超过 5 mm|1.601|2.660|
|终点到达|被再次阻断|47.321|

无法从服务取得精确物理插入时刻。首帧原始与注册时间戳分别同为 9.020、14.828 仿真秒，代价云为 9.105、14.905。第二次撤销到恢复约 2.206 墙秒。共两次过期拒收、两次重复拒收；终态清理另发一次空路径，不算第三次障碍。失效至新版本的 23、42 个 GT 反馈与保持点距离均为 0，未发现继续发送旧路运动指令。

三个版本按当时有效 SDF 独立扫掠下界 1.086 / 0.2578 / 0.15334 m。1,606 次模型 GT，按插入时序检查相邻反馈连线，球半径 0.454 m，间距 ≤0.03 m，统一额外扣 0.015 m；实际最小下界 0.15329 m。跟踪均值 0.00727、峰值 0.014 m，终点误差 <0.001 m。参考按同版本相邻运动指令墙钟差计算最高 0.21349 m/s。GT 按仿真时间差分，速度峰值 0.36842 m/s、加速度峰值 9.4467 m/s²，最大采样间隔 0.20 s。驱动离散设置位置，不能解释为真实可实现动力学。静态架无物理碰撞响应，正净空说明反馈折线及包络没有几何交叠，不等价于接触传感器测试或任意两采样间运动保证。

## 失败记录与复现

[原始轮次索引](m2final/)。g1 启动等待代价云超时：原 APF 需先有路径。g2 先取原始/注册云。d1 完成接管但同步等待插入，不作最终运动中证明。offset1/front1 新路径后代价云尚未刷新，触发过期；增加等待新帧，offset2 完成。front2 运动中再次过期并退出，未保存具体超时源，不能断定根因；front3 独立复测完成。sealed2 和 cleansealed 正确拒绝。demo1 虽然旧版新指令为零，但已发目标导致两次撤销后均有 14 mm 暂态位移，见[评分](m2final/demo1/score.json)；demo2 改为原始命中即暂停推进，保持至版本接管。此结果不保证所有通信延迟下零超调。旧轮和原始进程日志保留在宿主机 /data/workspace/SkySentinel/logs/final-*，未提交整个 logs。g2 原始 npy、渲染 world 和运行日志需在该机按校验表访问。实验仅验证限定窗口，未证明完整生产避障、真实碰撞反馈或 FAST-LIO 运动精度。

容器内从 /workspace/SkySentinel 执行，先确认域/端口空闲。每次使用新输出目录，主机录制先运行 python3 scripts/m2final/record.py logs/new-double。其他场景选 geometry、front、offset、sealed。干净检出构建用 scripts/build.sh --packages-select sky_sentinel_exploration sky_sentinel_world；M1 用 python3 scripts/m1_mode_a_start.py --mode gazebo_kinematic --duration-s 40。

```bash
source scripts/env.sh
export ROS_DOMAIN_ID=97 ROS_LOCALHOST_ONLY=1 GAZEBO_MASTER_URI=http://localhost:11497
export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia
# 若缺 reader，在空闲容器使用检出内源码编译
test -x /tmp/r1reader || g++ scripts/m2/read_tree.cpp -loctomap -loctomath -o /tmp/r1reader
python3 scripts/m2final/trial.py double logs/new-double --viz
OPENBLAS_NUM_THREADS=1 python3 scripts/m2final/score.py logs/new-double
```

版本：57f9dba 冻结；63cdf36 原规划器输入；7d28f9e 反馈、插柱及录像；87195e6 同轮评分；c6f6915 提前保持与漂移核验。最后一次变更由 demo2 验证；干净检出和其他回归在此变更前，未声称对最终提交逐项重跑。没有推送。收尾确认只剩本轮 ROS CLI daemon 后，原容器恢复 exited。
