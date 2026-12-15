# M1 干净检出验收

**PASS（Gazebo 运动学探索）**。基线 c5ed273 没有跟踪 exploration 包、两个入口或 M1 测试，直接使用旧 install 无法证明可复现。c42971a 将必要文件纳入版本管理，使 env.sh、build.sh、启动器和测试均从当前检出解析项目路径。原工程挂载为只读，ROS 2 Humble 软件与已编译的 Underlay 是外部先决条件。

将 c42971a 的 git archive 解包到既有容器 /tmp/r1-clean-src，目录中没有原工作区的 build/install/log。运行 scripts/build.sh --packages-select sky_sentinel_exploration sky_sentinel_world 两包成功。source scripts/env.sh 后的探索包前缀位于新目录的 drone_ws/install。运行 python3 scripts/m1_mode_a_start.py --mode gazebo_kinematic --duration-s 40，读到新检出的 world、launch 与配置。874 条里程计、427 条注册点云、847 条本地地图消息和 35 条 B-spline；按 MAX_DURATION_REACHED 结束，三个 PX4 输入均为零发布者。见 [终态报告](m2r1/clean.json)。

首次实验与同 domain 的离线回归重叠，隔离监测发现 layered_global_planner，触发 SAFETY_VIOLATION。保留[该轮终态](m2r1/clean_conflict.json)，第二轮独立域 82 完成。原启动器在有报告时返回零，包括安全退出；本次按报告字段判定。结论限上述 M1 入口，不涵盖全部旧 M0.5 文件或真实飞行。

## 最终代码复验

**PASS**。对 c0fc23e 再执行 git archive，解包至另一个全新目录 /tmp/r1-clean-c0fc23e。使用域 91、localhost 和 Gazebo 11491。两包重新构建成功，ros2 pkg prefix sky_sentinel_exploration 输出 /tmp/r1-clean-c0fc23e/drone_ws/install/sky_sentinel_exploration。用检出内 read_tree.cpp 新编译 /tmp/r1-clean-reader，运行 scripts/m2/scenarios.py 读取检出内 aligned.bt，[八项回归](m2r1/clean_scenarios.json) 全部满足原判据。随后实际运行 40 s 运动学探索，[终态文件](m2r1/clean_final.json) 包含 868 条 odom、433 条注册云、851 条地图、47 条 B-spline、3988 条位置指令，隔离通过。独立检出验证的是 M1 探索和 M2 离线规划。实时插柱在主工作区运行。git archive 无 .git，调用 git rev-parse 的采集元数据工具需真实 Git checkout。
