# 依赖与复现边界

SkySentinel 是 Overlay 工程。`scripts/build.sh` 和 `scripts/env.sh` 默认使用 `/workspace/mid360-uav-sim`，也可以通过 `SKY_SENTINEL_UNDERLAY_ROOT` 指向已核实的 Underlay。该路径必须包含 `drone_ws/install/setup.bash`。

已记录但仍需在目标环境核实的组件包括 Ubuntu 22.04、ROS 2 Humble、Gazebo Classic 11、PX4 v1.14.3、Micro XRCE-DDS Agent v2.4.2、Livox、FAST-LIO2、FUEL 和 OctoMap。未知的 Underlay commit、补丁或本机编译选项不在本文件中编造。

验证层级必须分开记录：

1. **Overlay 构建**：已有 Underlay 下运行 `scripts/build.sh`。
2. **独立工作区**：需要完整 Underlay 源码、依赖和版本锁定，当前 `NOT RUN`。
3. **全新容器/系统复现**：需要 Dockerfile 或等价安装流程，当前 `NOT RUN`。

PX4 SITL_CONTROL 还要求容器隔离、PX4 进程核验、FAST-LIO2 反馈和安全策略通过；不要把 KINEMATIC 或 OBSERVE_ONLY 结果写成 SITL 飞行验收。
