# 根 AGENTS.md 增量合并说明

本文件不是对当前根 AGENTS.md 的覆盖版本。仓库根文件可能在最近的重构中发生变化，移交时尚未读取实际宿主机的最新版。请先在 `/data/workspace/SkySentinel` 查看根 AGENTS.md，保留机器人原有开发约束，将下列章节与其合并去重；如根规则发生冲突，优先协商修改而非绕过。保留 `apps/ground_station/AGENTS.md` 作为具体规则；不在根重复全文。

---

## Ground Control Station (GCS)

- SkySentinel 从自主工业巡检仿真软件扩展为同一仓库中的地面站 + 机器人系统。地面站源码维护于 `apps/ground_station/`；现有 ROS 2 业务包仍维护于 `drone_ws/src/`，不得创建第二个 ROS 工作空间或复制整套 Underlay。
- 地面站产品设计与阶段验收以 `docs/gcs/project_design.md` 为准。开发地面站前必须阅读 `apps/ground_station/AGENTS.md`。冻结视觉交互基线位于 `apps/ground_station/prototype/`，三个工作区为飞行台、任务规划、巡检档案。
- 保留现有仓库/容器/ROS overlay 与 Underlay 只读约束。UI → Gateway → 类型化 ROS 业务接口。不得在 UI/Gateway 绕开 Motion 安全控制权限或构造直接飞控指令；默认只读/Mock，SITL 必须明确授权与独立预检。GT 不进入控制或推理。
- 正式代码、设计、配置、测试和必要验收证据均保存于本地 SkySentinel Git 仓库，允许任意 AI 工具、IDE 或人工开发；不以 ChatGPT Sites/Figma/GPT 或某云平台作为运行依赖。每个有意义的工作提交按单一功能进行本地 Git commit，是否推送由用户授权。
- 新增地面站改动须验证不破坏现有 M0-M6 / Phase 2 机器人能力；原验收证据不重新命名或杜撰。UI 原型、ROS 只读观测、运动学、PX4 SITL 和真机结果分开记录。

---

如工程规范需要调整，可由实施 AI 实际修改根 AGENTS.md 和相关配置，但要记录原因与变更范围，并按现有仓库历史小步提交。
