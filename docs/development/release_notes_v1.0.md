# SkySentinel V1.0 Release Notes Draft

这是本地发布准备草稿，不代表已创建 GitHub Release、Tag 或远程发布。

## Included

- ROS 2 Humble / Gazebo Classic 11 Overlay，包含 10 个正式 ROS 2 Package。
- Underlay Mode A / Mode B 算法复用，三态地图、路径版本仲裁和统一 Motion 安全边界。
- 工业设备视觉感知、多目标 Mission、异常识别、媒体归档、人工复核和 HTML/JSON 报告。
- 本地 Web GCS，提供真实 ROS 反馈、REST/SSE 状态流和 SQLite ArchiveStore。
- Zone A 探索和 Zone C 巡检的 KINEMATIC profile 配置，以及只管理自身实例的生命周期入口。

## Verification boundary

- GCS-3 在 KINEMATIC 范围内已完成并有报告证据。
- Phase 2 包含独立 PX4 SITL 历史验收证据，不能与 KINEMATIC 结果混为同一运行。
- GCS-4 统一系统长期稳定性和完整恢复矩阵仍为 `BLOCKED / NOT RUN`。
- 真实硬件、ARM、Offboard 和现场飞行不属于本地发布候选的验证结论。

## Suggested repository metadata

建议 GitHub About 和 Topics 使用 `robotics`、`ros2`、`autonomous-drone`、`industrial-inspection`、`gazebo`、`px4`、`lidar`、`slam`、`ground-control-station`。这些设置需要仓库所有者在 GitHub 上单独确认，本轮不修改远端。

根项目许可证尚未由仓库所有者确认，本轮不新增 `LICENSE`，仅保留现有第三方许可说明。
