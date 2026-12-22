# SkySentinel Ground Control Station

本地 Web 地面站由 `frontend/`、`gateway/` 和 `contracts/` 组成。冻结的 `prototype/` 可独立运行，作为 v0.2 视觉参考。正式页面使用 ROS 2 反馈，保留飞行台、任务规划和巡检档案三个工作区。

## 启动与停止

在宿主机 SkySentinel 仓库根目录执行以下命令。使用现有 `skysentinel-dev` 和只读 Underlay。完整 KINEMATIC 场景优先使用统一 profile 入口，Gateway 会由运行实例管理。

```bash
docker exec -it -w /workspace/SkySentinel \
  -e SKY_SENTINEL_UNDERLAY_ROOT=/workspace/mid360-uav-sim \
  skysentinel-dev bash -lc '
    ./scripts/skysentinel.sh preflight --profile zone_c_inspection && \
    ./scripts/skysentinel.sh start --profile zone_c_inspection'
```

`zone_a_exploration` 和 `zone_c_inspection` 分别绑定自己的 ROS Domain、Gazebo URI、地图/任务资源和 Gateway 端口，不能混用 A 区地图与 C 区 Mission。查看或停止由统一入口创建的实例：

```bash
docker exec -it -w /workspace/SkySentinel skysentinel-dev ./scripts/skysentinel.sh status
docker exec -it -w /workspace/SkySentinel skysentinel-dev ./scripts/skysentinel.sh stop
```

当前 `skysentinel-dev` 没有宿主端口映射。浏览器访问需要项目已有的本地 loopback 代理，或在受控本地环境显式提供端口转发。历史实例不会被新入口接管或停止。

```bash
docker exec -w /workspace/SkySentinel skysentinel-dev ./scripts/build.sh

docker exec -it -w /workspace/SkySentinel \
  -e ROS_DOMAIN_ID=162 -e ROS_LOCALHOST_ONLY=1 \
  -e GAZEBO_MASTER_URI=http://127.0.0.1:11482 \
  -e GCS_MODE=KINEMATIC skysentinel-dev bash -lc '
    source scripts/env.sh &&
    exec python3 scripts/gcs2_kinematic_start.py \
      --map docs/validation/m3/r18/snapshot.bt \
      --spawn-world 5.72 13.77 1.33'
```

正式的 Zone C `T2 → T1` 巡检使用覆盖设备观测位姿的地图和清单。A 区 `snapshot.bt` 只适用于 M3 探索演示，不能用于 Zone C 设备任务。

```bash
docker exec -it -w /workspace/SkySentinel \
  -e ROS_DOMAIN_ID=192 -e ROS_LOCALHOST_ONLY=1 \
  -e GAZEBO_MASTER_URI=http://127.0.0.1:11592 \
  -e GCS_MODE=KINEMATIC skysentinel-dev bash -lc '
    source scripts/env.sh &&
    exec python3 scripts/gcs2_kinematic_start.py \
      --mission \
      --mission-config drone_ws/src/sky_sentinel_mission/config/gcs2_zone_c_mission.yaml \
      --map config/maps/zone_c/tunnel.bt \
      --spawn-world 15 18.5 2.055'
```

在另一个宿主终端启动本机转发，需要已有的 `socat` 和 Docker CLI。

```bash
python3 scripts/gcs2_loopback.py
```

打开 `http://127.0.0.1:18765`。依次在两个终端按 Ctrl+C 停止转发及仿真。外部 ROS 域、Gazebo 端口或本机 GCS 端口已有使用者时，先选择空闲值。转发支持 `--port` 和 `--gateway-port`，两端均使用 IPv4 loopback。

省略 `GCS_MODE=KINEMATIC` 时，Gateway 使用 `OBSERVE_ONLY`。如果已有隔离 ROS 实例，可以在同一 ROS 域单独运行 `apps/ground_station/run_gateway.sh` 接入只读监控。启动器仅用于 Gazebo 运动学模式，保留仓库原有 `scripts/bringup.sh` 的其他运行入口。

## 操作

- 飞行台显示 ROS 位置、姿态朝向、速度、实际轨迹、实时 RGB、点云和版本化占据切片。2D 支持地图选点，3D 为等轴投影。点云按消息时间戳转换到 `world`。
- 任务规划支持地图选点或手填航点，编辑世界坐标、高度、yaw 和顺序。沿已验收 A 区可试用 `(6.12, 14.30, 1.40, 0)`、`(6.48, 15.12, 1.48, 0)`。先预览，再确认执行。使用 Motion 遥测核对路径版本和终态。返航时选择「预览返航」，确认后执行 Navigation 认证的启动悬停点航线。
- `--exploration` 启动独立 Mode A 图，在启动命令中用该选项替换 `--map` 及其路径，并使用默认出生点。任务规划页可启动、取消和查看 90% 覆盖率目标的探索。成功后等待「地图交接 READY」，再进行路线预览及执行。当前与 `--map`、`--mission` 互斥。
- `--mission --map …` 启动正式巡检 Mission。巡检档案从配置读取设备 ID；任务结果来自机器人。规划不通过时，任务报告原因。设备完整导航仍受地图范围限制。

[项目设计与接口](../../docs/gcs/README.md) · [GCS-2 验收报告](../../docs/validation/GCS-2_acceptance_report.md)
