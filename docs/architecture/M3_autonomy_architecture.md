# M3 任务管理 · KINEMATIC_SIM

基线 main 91e0641 包含 c6f6915；此后的 M2 证据、日志忽略、M0.5 依赖和 M1 文档未修改 M2 跟随器。正式录像在 [demo2](../validation/m2final/demo2/rviz.mp4)。原 M2 依赖临时 reader、固定历史地图和单目标，M1 的覆盖区域和 FUEL 范围原先分开配置。故按以下边界集成，不改变规划算法。

1. 容器干净 shell 运行 scripts/build.sh、scripts/m2/build_reader.sh，再 source scripts/env.sh。reader 用容器已有 g++ 和 liboctomap 构建至本检出 drone_ws/build/m2_tools，所有原 M2 入口默认共用；不依赖 /tmp 下旧二进制。
2. 一个任务拥有一个 Gazebo、一个 Mid-360、一个运动学驱动。所有任务坐标是 camera_init 米、yaw 弧度，world 平移 (4,14,0.055)。Mode A 独占运动，复用 FUEL、M1 终止策略和区域统计，M2 的 octomap_server 同步接收同源雷达射线；不是直接序列化 SDFMap。
3. 只有满足探索条件才撤下探索进程、冻结本轮地图并校验摘要和三态。超时、停滞与安全退出均不交接。确认旧发布者退出再启动 Mode B。禁止读历史地图兜底。
4. 同轮 worker 重载快照，目标序号、地图摘要和版本隔离异步结果；复用 M2 Final 扫掠、撤销、APF 和全局重规划。逐目标用 Gazebo 位置和旋转反馈判到达。异常停止推进并回收本轮进程组，保留事件与失败数据。
5. 按基线回归、干净检出、限定场景联调、冻结标准、三轮独立任务顺序验收。运动学不代表飞控或动力学，M0.6.3 风险不关闭。
