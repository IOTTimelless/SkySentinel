# M3 任务管理 · KINEMATIC_SIM

> **历史阶段文档**：本文记录 M3 阶段 KINEMATIC 探索到导航闭环设计；当前总体架构唯一入口见 [`overview.md`](overview.md)。

基线 main 91e0641 包含 c6f6915；此后的 M2 证据、日志忽略、M0.5 依赖和 M1 文档未修改 M2 跟随器。正式录像在 [demo2](../validation/m2final/demo2/rviz.mp4)。原 M2 依赖临时 reader、固定历史地图和单目标，M1 的覆盖区域和 FUEL 范围原先分开配置。故按以下边界集成，不改变规划算法。

1. 容器干净 shell 运行 scripts/build.sh、scripts/m2/build_reader.sh，再 source scripts/env.sh。reader 用容器已有 g++ 和 liboctomap 构建至本检出 drone_ws/build/m2_tools，所有原 M2 入口默认共用；不依赖 /tmp 下旧二进制。
2. 一个任务拥有一个 Gazebo、一个 Mid-360、一个运动学驱动。所有任务坐标是 camera_init 米、yaw 弧度，world 平移 (4,14,0.055)。Mode A 独占运动，复用 FUEL、M1 终止策略和区域统计，M2 的 octomap_server 同步接收同源雷达射线；不是直接序列化 SDFMap。
3. 只有满足探索条件才撤下探索进程、冻结本轮地图并校验摘要和三态。超时、停滞与安全退出均不交接。确认旧发布者退出再启动 Mode B。禁止读历史地图兜底。
4. 同轮 worker 重载快照，目标序号、地图摘要和版本隔离异步结果；复用 M2 Final 扫掠、撤销、APF 和全局重规划。逐目标用 Gazebo 位置和旋转反馈判到达。异常停止推进并回收本轮进程组，保留事件与失败数据。
5. 按基线回归、干净检出、限定场景联调、冻结标准、三轮独立任务顺序验收。运动学不代表飞控或动力学，M0.6.3 风险不关闭。

## 运行和取消

在现有 skysentinel-dev 容器的 /workspace/SkySentinel 干净 shell 中执行。每轮给一个不存在的输出目录。启动器限定 localhost、域 103、Gazebo 11503；不要与另一个模拟器共用。录像可在启动前从宿主机项目目录执行 `python3 scripts/m2final/record.py logs/m3-example`，要求 X11 可见且只有一个 final.rviz 客户端。

```bash
scripts/build.sh
scripts/m2/build_reader.sh
scripts/m3/run.sh logs/m3-example --config scripts/m3/mission.json --viz --inject
```

日常任务去掉 `--inject`；它只为示例的 A1→A2 路段安排两根立柱，不是传感器输入。使用独立 JSON 文件指定 min/max、覆盖阈值、无前沿等待、停滞限制、探索及全程墙钟预算，targets 按数组顺序给唯一 id、xyz、yaw、type。区域必须含原 FUEL 起始参考点 (0,0,1.5)，实际起始悬停为 (0,0,0.8)，本轮不支持任意起点。目标同时受当前三态地图、可达高度层和碰撞包络约束。配置错误在仿真前拒绝。取消用 Ctrl+C 或在另一终端创建 `touch logs/m3-example/CANCEL`。复核演示在新的容器 shell 中执行：

```bash
source scripts/env.sh
OPENBLAS_NUM_THREADS=1 python3 scripts/m3/audit.py logs/m3-example
```

复核器针对冻结的三目标、双注入协议；普通任务的成败看 result.json 及 events.jsonl，不能用该协议评价任意目标数量。

## 运行时边界

- `scripts/m3/run.py` 启动前检查锁、已有控制源和仿真服务。两路云连续预热 2 秒，再启动 Mode A。任务计时用单调墙钟；传感器时间用仿真时钟。原始云、注册云、里程计超过 0.8 s 或 Gazebo 反馈超过 0.5 s 即退出；导航另有 M2 数据新鲜度检查。共享域异常、取消、超时均停止推进，关闭本轮进程。取消并非硬实时急停。
- M1 的终止信号只表示覆盖或无前沿条件成立，不等于已停机。探索继续至至少 3 条 B-spline，并在预算内用本轮地图探测移交点与目标净空。找不到窗口返回 NO_SAFE_HANDOVER。正式快照在撤下 Mode A 后重取，常驻 GetOctomap 客户端最多请求 3 次，校验时间、帧、树类型和数据。无效地图、不可达或候选失效均不跳过目标。探索按 M1 二维统计，不承诺所有三维体素已知。
- `/planning/pos_cmd` 从 FUEL 的 traj_server 切换到唯一的 Mission 发布者。运动学驱动的 Gazebo 反馈是本实验的位置依据，不代表 FAST-LIO 实飞。每个目标执行全局规划，航向是目标 yaw，不保证转动动态学。到达由位置和 yaw 联合判定。
- `scripts/m3/monitor.py` 在剩余路径附近检查 2.4 m 内的雷达回波；回波簇触发保持，注册云和局部代价格确认更新。原始 .bt 固定，工作图只将实测格置 OCCUPIED，同列旧 FREE 因遮挡变 UNKNOWN。更新累积，当前不做移除物体后的自动清空。请求用目标 ID、地图 revision 和占据摘要隔离，接收前扫掠。第一次 APF 不能完成则尝试有界恢复；第二次按验证策略在 APF 失败后强制尝试全局重规划。
- RViz：黄线为实际轨迹，蓝色首路、红色撤销、绿色当前路径；三态底图显示 z=2 m 切片（紫未知、青自由、橙占据），另显示三维占据与实时注册云。Frontier 仅在可视化中将 FUEL 的地图数值标注为 camera_init。地图编号是本任务内 revision，跨任务用 snapshot.json 摘要核对。
