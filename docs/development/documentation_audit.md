# Documentation Audit

审计基于当前 Git HEAD `1e98fb1`（文档治理基线提交） 及工作区中已有的 GCS-4 未提交基线修改。历史验收报告保留原始结论，本文只记录当前入口、重复说明和已修复的漂移。

| 文档 | 用途 | 当前状态 | 处理 |
|---|---|---|---|
| `README.md` | 项目首页、验证边界、快速开始 | 曾把 GCS 写成未建设，并把 `bringup.sh` 写成完整入口 | 已更新为 GCS-3 PASS、GCS-4 BLOCKED 和 profile 入口 |
| `docs/architecture/overview.md` | 唯一总体架构入口 | Web/GCS 和统一入口说明落后 | 已补充 Gateway、ArchiveStore、`skysentinel.sh` 和 GCS-4 边界 |
| `docs/interfaces/ros2_interfaces.md` | ROS 2 类型、Topic、Service | 当前契约说明可用 | 保留，接口变化时同步更新 |
| `docs/interfaces/ground_station_api.md` | Gateway REST/SSE 和归档接口 | 原先缺失正式入口 | 新增，内容来自 `gateway.py` 路由 |
| `apps/ground_station/README.md` | 地面站启动、操作和边界 | 主要依赖历史 GCS2 命令 | 已加入统一 profile、无端口映射边界和 GCS-3 说明 |
| `docs/gcs/README.md` | GCS 阶段导航 | 覆盖 GCS-0 至 GCS-2，缺 GCS-3/GCS-4 | 已补充 GCS-3/GCS-4 入口 |
| `docs/deployment/SkySentinel_Deployment_Guide.md` | 运行环境和生命周期 | GCS-4 基线已新增 | 保留作为部署权威补充，不能代替真实运行验收 |
| `docs/roadmap/current_status.md` | 当前状态和未完成项 | 保留历史阶段边界 | 后续功能交付同步更新 |
| `docs/validation/` | 阶段验收、失败记录和证据 | 历史资料完整 | 不删除、不改写历史失败结论 |
| `AGENTS.md` | 长期开发规则 | 已有文档同步要求 | 作为 Definition of Done 约束 |

## 当前权威入口

- 总体架构：`docs/architecture/overview.md`
- ROS 2 接口：`docs/interfaces/ros2_interfaces.md`
- Gateway 接口：`docs/interfaces/ground_station_api.md`
- 快速开始：`docs/guides/quickstart.md` 与 `docs/deployment/SkySentinel_Deployment_Guide.md`
- GCS 导航：`docs/gcs/README.md`
- 验收索引：`docs/README.md` 和 `docs/validation/`

## 已知文档边界

`scripts/bringup.sh` 是业务组合 Launch，不负责完整 Gazebo、Mapping、Navigation、Gateway 编排。完整 KINEMATIC profile 使用 `scripts/skysentinel.sh`，但 GCS-4 的长时稳定性、三轮独立运行和完整恢复矩阵仍为 `NOT RUN`。Phase 2 的 PX4 SITL 证据与 GCS-3 的 KINEMATIC 证据分开引用，不能合并成单一飞行指标。
