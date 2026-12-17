# M2 Mode B 源码审计（STATIC VERIFIED）

> **历史阶段文档**：本文记录 M2 阶段对 Underlay Mode B 的源码审计；当前总体架构唯一入口见 [`overview.md`](overview.md)。

以下相对路径以原工程 drone_ws 为根。原启动入口 start_mode_b_stack_to_offboard.sh:372 开始先启动 OctoMap，再启动高度层与规划栈，随后接入控制。M2 只实例化规划组件。

|分类|源码与函数|实质和复用边界|
|---|---|---|
|A|src/FUEL/fuel_planner/plan_env/src/sdf_map.cpp:43、72、348；map_ros.cpp:221、263、332|SDFMap 原点为负半长、负半宽及 ground_height。未观测是低于 clamp_min 的哨兵。命中/穿越更新 log odds，膨胀和 ESDF 在独立数组中。可视化占据云被裁剪，仅有端点不能反推出自由空间。|
|A|start_mode_b_stack_to_offboard.sh:376；系统包 octomap_server 2.3.1，BSD；liboctomap 1.9.7|原配置 camera_init、body、0.1 m、最大射程 5 m。M2 以 M1 分辨率 0.15 m 在探索同时插入原始传感器射线，服务 GetOctomap 导出二进制。没有复制 ESDF。|
|C|src/octomap_height_layer_server/src/octomap_height_layer_server.cpp:152、221–269，Apache-2.0|对齐 projected_map 的尺寸和原点，六个高度分别在 ±0.20 m 以 0.05 m 采样。占据优先，其次全已知自由；部分未知但投影为 0 时 Rule 3 放行，以缓解稀疏观测。规划器会使用此类格；投影数组边界以外不会产生格。普通导航改从原树保守提层。|
|B|src/my_mission/my_mission/layered_global_planner.py:73、133、157、353、386|Odometry、PoseStamped 目标、六张 transient-local OccupancyGrid、可选局部障碍点；发布两条 Path。26 邻域分层 A*，米制欧氏代价与启发式，层距固定 0.25 m，部分对角中间态检查，生成格中心折线，无平滑。未知中心被阻塞但未知边缘未膨胀，端点 z 吸附最近层，姿态恒等；失败发空路径。Overlay 同步取候选，补精确端点并逐段审查后交付。|
|B|同目录 local_cost_volume_apf.py:138、276、307、326、427、545|滚动 5×5×3 m，0.15 m 体素，射线更新、历史衰减、膨胀。Odometry + cloud_registered + layered_path → velocity、velocity_valid、replan_request。吸引前视点并叠加近障排斥，危险时二选一切向；负代价格可入选，有限候选和瞬时力不能保证绕行收敛。M2 仅消费建议进行运动学积分和包络检查。|
|B|同目录 global_replan_manager.py:66、80、108|Bool 上升沿，仅最近 180 s 目标，最短间隔 3 s，默认延迟 0.5 s 后重发原目标；没有版本号，队列延迟期间目标替换可过期。Overlay 同步处理更新，先撤销旧结果。|
|A/C|同目录 camera_capture_node.py:30、45；layered_path_offboard.py:111、149、424|拍照是 Trigger /camera/capture，读取最近图像。Offboard 节点有三个 PX4 输入发布端和 start_mission 服务，仅审查。my_mission/package.xml 许可证为 TODO，仅从本地 Underlay 导入。|
|D|SkySentinel scripts/m2|地图来源及校验、保守六层、连续包络复核、有序目标与可视化。|

FUEL 工作树 HEAD 为 64384d9ff0f06b2e570133b67660f6cd286dff31；my_mission 所在原工程没有提供顶层 Git HEAD。未迁移第三方源码。本次运行的探索数据来自 Gazebo 运动学模式，不能代替 FAST-LIO 飞行证据。
