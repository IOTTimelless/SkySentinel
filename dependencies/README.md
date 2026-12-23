# 依赖与复现边界

本目录是 SkySentinel 依赖治理的唯一权威清单：

- [versions.yaml](versions.yaml)：记录容器镜像、ROS 2 Humble 包版本、Gazebo、PX4、Python 关键包、Underlay 来源状态、Overlay 对 Underlay 包的依赖映射，以及本地补丁清单。
- [patches/](patches/)：存放 2026-12-23 经授权应用的 3 个 Mode A 退出生命周期最小补丁（unified diff，`-p1` 相对于 `mid360-uav-sim/`）。

## Underlay 来源与可复现性缺口

`scripts/build.sh` 和 `scripts/env.sh` 默认使用 `/workspace/mid360-uav-sim`（宿主机 `/data/workspace/mid360-uav-sim`），可通过 `SKY_SENTINEL_UNDERLAY_ROOT` 覆盖。该目录必须包含 `drone_ws/install/setup.bash`。

**真实来源状态（如实记录，不编造 commit）：**

- `/data/workspace/mid360-uav-sim` **不是 Git 仓库**（无 `.git` / remote / commit），由本地迁移归档 `UAV Simulation.tar.xz` 解压得到（归档本身的远端来源 URL 未知）：
  - 文件大小：`1913224292` bytes（1.8G）
  - 修改时间：`2026-12-01 15:16:00 +0800`
  - SHA-256：`bfdbd0d76783765d74547fce2f2224192250421bfa5345836f764b5314daa29a`
- `UAV_ENV_RECORD/`（2026-11-03 迁移快照）记录了若干干净子仓的精确 commit（见 `versions.yaml` 的 `uav_env_record_pinned_commits_20261103`：`gazebo_enway`、`sdformat9`、`livox_sdk2`、`livox_ros_driver2`、`nlopt`、`px4_msgs`），以及 `apt_packages.txt` / `python_packages.txt` / `os-release.txt` / `kernel.txt`。
- 仅 `PX4-Autopilot/` 具备独立 Git 历史（tag `v1.14.3`，commit `1dacb4cdef2d7145754fc788fa8dc482eed74b40`，且含迁移快照记录的本地修改/删除文件）；`Micro-XRCE-DDS-Agent-v2.4.2` 与 `drone_ws/src/` 本地包均为无 Git 历史拷贝。
- Python 依赖当前为 `unpinned`（`versions.yaml` 仅记录容器内实测版本）。
- `skysentinel-dev` 容器（镜像 `mid360-uav-sim:humble-jammy`，`sha256:6d761b365c531d82ac71dc806bb14e0579a032494e8b4e386e2c579f058413c8`）将 `/workspace/mid360-uav-sim` 以 **只读（ro）** 方式挂载。

## 3 个本地 Mode A 退出补丁

原始文件已备份在 `/data/workspace/SkySentinel/logs/underlay_backup_20261223/`（不纳入 Git 提交）。

| 补丁文件 | 目标文件 | ROS 包 | 解决的问题 |
| --- | --- | --- | --- |
| `patches/traj_server_shutdown.patch` | `drone_ws/src/FUEL/fuel_planner/plan_manage/src/traj_server.cpp` | `plan_manage` | `ros::spin()` 后释放全局 `ros::Publisher` 和 `percep_utils_`，消除退出时 Fast DDS `std::system_error`（`-6`/`-11`） |
| `patches/waypoint_generator_shutdown.patch` | `drone_ws/src/FUEL/uav_simulator/Utils/waypoint_generator/src/waypoint_generator.cpp` | `waypoint_generator` | `ros::spin()` 后释放全局 `ros::Publisher`，消除 `__pthread_tpp_change_priority` 断言（`-6`）或卡死被 `SIGKILL`（`-9`） |
| `patches/fuel_input_bridge_shutdown.patch` | `drone_ws/src/my_mission/my_mission/fuel_input_bridge.py` | `my_mission` | `finally:` 中屏蔽 `SIGINT`/`SIGTERM` 并检查 `if rclpy.ok():` 再调用 `rclpy.shutdown()`，消除 `RCLError`（`1`）和 `KeyboardInterrupt`（`-2`） |

### 在全新/未打补丁的 Underlay 上应用与增量重建

1. **前置检查与幂等性判定（dry-run，不修改源文件）：**

   - 未打补丁副本执行 `patch --batch --forward -p1` → 返回 `0`（已于 `/tmp` 副本验证全部 3 个补丁通过）。
   - 已打补丁副本再次执行 `patch --dry-run --batch --forward -p1` → **不会静默覆盖**，返回 `1` 并提示 `Reversed (or previously applied) patch detected! Skipping patch.`。
   - 已打补丁副本执行 `patch --dry-run --batch --reverse -p1` → 返回 `0`，可据此确认补丁已生效：

   ```bash
   for p in /data/workspace/SkySentinel/dependencies/patches/*.patch; do
     if patch --dry-run --batch --reverse -p1 -d /data/workspace/mid360-uav-sim < "$p" >/dev/null 2>&1; then
       echo "ALREADY APPLIED: $p"
     else
       patch --dry-run --batch --forward -p1 -d /data/workspace/mid360-uav-sim < "$p"
     fi
   done
   ```

2. **应用补丁（需明确授权修改 Underlay，并先备份原文件）：**

   ```bash
   for p in /data/workspace/SkySentinel/dependencies/patches/*.patch; do
     patch --batch --forward -p1 -d /data/workspace/mid360-uav-sim < "$p"
   done
   ```

3. **增量重建受影响的 3 个包**（因 `skysentinel-dev` 以只读挂载 Underlay，使用同一镜像的临时 `--rm` 容器以读写方式挂载，不重建或修改 `skysentinel-dev`）：

   ```bash
   docker run --rm -u $(id -u):$(id -g) \
     -v /data/workspace/mid360-uav-sim:/workspace/mid360-uav-sim:rw \
     sha256:6d761b365c531d82ac71dc806bb14e0579a032494e8b4e386e2c579f058413c8 \
     bash -lc 'source /opt/ros/humble/setup.bash && source /workspace/mid360-uav-sim/drone_ws/install/setup.bash && cd /workspace/mid360-uav-sim/drone_ws && colcon build --symlink-install --packages-select plan_manage waypoint_generator my_mission'
   ```

## 验证层级边界

1. **Overlay 构建**：在已有 Underlay 下运行 `./scripts/build.sh`（见 P0 Task D 验证结果）。
2. **独立工作区**：依赖未纳入 Git 的 `UAV Simulation.tar.xz` 归档与上述补丁流程，当前 `NOT RUN`（无干净远端拉取链路）。
3. **全新容器/系统复现**：依赖本地 Docker 镜像 `mid360-uav-sim:humble-jammy`，当前 `NOT RUN`。
4. **PX4 SITL_CONTROL**：需要额外容器隔离、PX4 进程核验、FAST-LIO2 反馈和安全策略通过；不要将 KINEMATIC 或 OBSERVE_ONLY 结果写成 SITL 飞行验收。
