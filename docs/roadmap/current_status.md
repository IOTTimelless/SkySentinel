# 当前状态与技术债务

更新时间：2026-12-17（以当前 checkout 与 `skysentinel-dev` 实测为准）

## 已确认（本轮实测通过）

- 10 个正式 ROS 2 package 位于 `drone_ws/src`，在 `skysentinel-dev` 干净隔离构建 10/10 通过（13.0 s）。
- 全部 32 个测试文件、152/152 自动化测试通过（含新增 Mission `PAUSE`/`RESUME` 防提前返航回归测试）。
- Mission、Navigation、Motion 保持 typed service 契约；已修复 Mission `PAUSE` 提前返航、`START` 并发重入、`GazeboKinematicDriver` 外部轨迹拒收条件、`UnifiedSITLMotionNode` Abort 移交异常掩盖与退出清理、`navigation.launch.py` 无效默认节点及正式包硬编码容器路径。
- `scripts/bringup.sh` 在 `kinematic`、`observe_only`（零 `/fmu/in/*` 发布者）、`sitl_control`（无核验 SITL workdir 时 fail-closed 拦截 `TAKEOFF`）三模式下均通过启动与零残留回收验证。
- GitHub Actions 工作流已扩展至全量脚本语法、配置/安全门禁/文档链接一致性校验及 14 个纯 Python 单元测试套。

## 未运行 / 未声称（NOT RUN）

- 全新系统 / 无预构建 Underlay 的从零复现（`NOT RUN`：Underlay 仍是外部只读前提）。
- 本轮治理后的在线全廊 Mode A（FUEL）+ PX4 SITL 同轮长时联飞（`NOT RUN`；历史 5 目标 PX4 SITL 巡检证据见 `docs/validation/Phase2_sitl_acceptance_report.md`）。
- 连续不剪辑 RViz2 GUI 录屏（`NOT RUN`：当前容器无 X11 显示环境）。
- GCS-2 的多设备导航仍为 `BLOCKED`。限定 A 区的探索地图交接已完成一次 KINEMATIC 闭环，Mode A 退出异常仍待处理。浏览器航点仿真闭环、实时 RGB、占据切片和断线恢复见 [GCS-2 验收报告](../validation/GCS-2_acceptance_report.md)。

## 技术债务

1. 历史阶段脚本与旧接口适配器（如 `/r1/request`、`MissionOrchestratorNode`）仍保留以维持历史复现，后续可按需逐步收敛。
2. `UnifiedSITLMotionNode` 中的 `px4-listener` 轮询仍使用短超时子进程，后续可进一步向纯 ROS 2 uORB 话题迁移以降低锁持有时间。
3. Underlay 版本、补丁和构建选项仍需可机器读取的锁定文件。
4. 根项目 `LICENSE` 属于法律选择，需项目所有者确认后添加；第三方许可证清单在 `sky_sentinel_description/THIRD_PARTY_LICENSES.md` 中持续维护。

GCS-2 探索地图采集已用 Gazebo 原始 Mid-360 数据验证。自动接管及接管后的实际导航仍待验收。

## GCS-3 载荷与档案（进行中）

- 已实现可独立测试的 SQLite 档案核心：任务、巡检、媒体、检测、人工复核和事件记录；媒体 SHA-256、幂等写入、完整性扫描以及 HTML/JSON 报告。
- Gateway 已增加真实相机帧拍照、MP4 录像、识别调用、档案查询和复核 HTTP 接口；默认仍为 loopback，未创建任何 `/fmu/in/*` 发布者。
- **NOT RUN**：本轮尚未在连续 Gazebo 运行中完成 GCS-3 的 60 秒相机/录像、T1/T2 视觉识别、断流恢复和 Gateway 重启恢复验收。
