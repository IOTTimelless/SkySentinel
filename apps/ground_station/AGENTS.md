# SkySentinel GCS - application development instructions

适用于 `apps/ground_station/` 子树。与仓库根 AGENTS.md 共同生效；若当前根规则有冲突，先报告并明确合并，不能静默绕过。本文与 docs/gcs/project_design.md 为地面站当前产品和工程基准，不依赖某一种 AI、IDE 或开发平台。

## 工作位置与复用
- 仓库根：宿主 `/data/workspace/SkySentinel`，容器 `/workspace/SkySentinel`，进入前通过 git rev-parse --show-toplevel 核实。
- 现有容器 skysentinel-dev / ROS 2 Humble / Gazebo Classic 11 / PX4 SITL；原工程 `/data/workspace/mid360-uav-sim` 在容器内 `/workspace/mid360-uav-sim`，按实际检查保持只读 Underlay。不要重建 Docker、复制原整套工程或另建 drone_ws。宿主可负责 Web；Gateway 的 ROS 部分在已核验 ROS 环境运行。
- 原十个 ROS 2 Package 是权威运行时。先读源码与实际 msg/srv 定义，复用 Mission、Navigation、Motion、Mapping、Perception；不重写 FUEL、APF、飞控、安全守卫或识别算法。可在 SkySentinel 范围内为缺失接口做最小必要修改，保留旧契约兼容并写回归；不修改 Underlay。

## 产品与代码边界
- 冻结 v0.2 原型的三工作区：飞行台、任务规划、巡检档案。系统诊断抽屉、统一地图、载荷面板、深色科幻工业风和中英文为基线。不要为每个 ROS 模块创建页面，新增控件必须真的有业务用途。允许有理由的易用性改进，记录决策，不整体换风格。
- 保留 prototype/ 可独立运行、明确 MOCK。正式业务在 frontend/、gateway/、contracts/；只在实现时新建目录。不得将 prototype/ 的合成定位、假异常结果或状态机接入真实模式。scripts/ 仅工程工具；测试与运行时代码分开。
- 建议 frontend React/TypeScript，Gateway Python/FastAPI/rclpy；可提出更合适实现，说明权衡并同步设计记录。使用真实类型化 ROS 契约和版本化 DTO；不凭文档猜字段。
- 前端不可直接调用飞控、发布任何 /fmu/in/*、调用 /set_entity_state 或开放通用 ROS 发布器。网关只能调用经审查的有限业务接口；既有 Motion + SafetyGuard 仍为唯一安全权威。
- 默认 MOCK 或 OBSERVE_ONLY。SITL_CONTROL 只有隔离预检通过、明确授权后才能运行；默认 enable_real_control=false，不提供真实真机入口。命令 ID、幂等、状态/权限门禁、时效检查及完整 ACK/终态必须由服务端验证。未经批准不能启动实际受控运动、改变参数、创建公网端口、关闭安全守卫或并行启动冲突仿真。
- 分清真实来源、时间域、坐标系、地图与路径 revision；过期数据明确标记。GT 仅评估/标示可视化，不进入控制和推理。IR/UV、相机、视频等能力确实缺失时显示 N/A / NOT RUN，不伪造。
- 仅本地可运行的构建及启动：锁定依赖、记录版本、可移植配置、无 GPT/云站点登录要求，凭证/运行数据不进 Git。默认 loopback；跨容器连接最小暴露。

## 测试与交付
- 每阶段先冻结验收条件，后自主实现，优先实际运行结果、异常用例、清理和可复现性。静态检查、单元测试、运行时验证、KINEMATIC、PX4 SITL、真机必须分别标记。
- 架构变更应更新 docs/gcs/ 与已有机器人契约和相关 README；不要复制历史报告。保留失败证据，未运行标 NOT RUN，不能把 mock UI 当实飞证据。
- 开始前 git status 与版本基线；完成一个有意义变更后运行相关构建和测试、git diff --check，核对未触碰原工程，更新 CHANGELOG；仅 stage 本任务文件，按功能本地 git commit，不改用户未提交工作。不进行 force push / reset --hard / 清理用户内容；未经用户明确授权不 push。
- 最终答复列实现路径、实测命令和关键结果、未完成/风险、Git commit/hash、下一阶段。遇到真机/危险操作、缺失关键权限和不可逆修改时才请求用户决定；普通可逆实现细节自行判断并推进。
