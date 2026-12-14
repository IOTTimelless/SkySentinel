# SkySentinel

地下工业设施自主巡检与三维环境感知仿真项目，目标是在地下综合管廊中完成自主探索、三维建图和多目标设备巡检。

项目设计基线见 [SkySentinel 项目设计书](docs/SkySentinel_Project_Design_Book_V1.0.pdf)，开发与安全约束见 [AGENTS.md](AGENTS.md)。设计书描述的是目标架构，具体功能和接口需以实际实现与验证结果为准。

`drone_ws/` 是 SkySentinel 的 ROS 2 overlay 工作空间；包含 `sky_sentinel_world` 场景资源包。

## 开发环境

使用 `skysentinel-dev` 容器，原工程以只读方式挂载为 underlay，项目工作空间位于 `/workspace/SkySentinel/drone_ws`。在宿主机执行：

```bash
docker start skysentinel-dev
docker exec -it skysentinel-dev bash --noprofile --norc
```

在容器的干净 shell 中构建，然后加载 overlay：

```bash
/workspace/SkySentinel/scripts/build.sh
source /workspace/SkySentinel/scripts/env.sh
```

M0.1 场景的运行与验证说明见 [基础管廊场景](docs/development/M-0.1_world.md)。容器默认使用 bridge 网络、私有 IPC 和 ROS 域 42；旧工程的启动脚本可能需要写入旧工程目录，不能假定在只读挂载下可运行。环境接入方案见 [M-1a 方案](docs/development/M-1a_environment_plan.md)。

容器默认环境的 `ROS_LOCALHOST_ONLY=1` 无法发现 PX4 的 XRCE-DDS 发布者；启动任何 ROS 节点前必须在所有终端加载 `scripts/env.sh`，该脚本设置为 `0`。容器使用独立 bridge 网络；不要将其视为 DDS 安全边界。

M0.5 无人机与基础感知启动入口及当前运行限制见 [接入记录](docs/development/M-0.5_bringup.md)。
