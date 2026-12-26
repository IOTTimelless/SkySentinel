---
name: skysentinel-delivery-workflow
description: >-
  SkySentinel 多智能体闭环研发与独立真实验证工作流。当用户要求按闭环工作流开发、修复或验收功能，
  需要严格隔离“开发实现 / 独立用例设计 / 独立实测执行 / 独立代码审查 / 总控证据审查”并确保真实
  Gazebo + PX4 SITL 端到端验证通过后再交付时触发。
---

# SkySentinel 多智能体闭环研发与独立验收工作流

本 Skill 用于杜绝“开发自测自判、缺少真实全链路取证、AI 说没问题但实测失败”的问题，强制把研发、测试设计、真实仿真执行、代码审查与最终交付拆分为独立角色，以客观运行证据作为唯一交付门禁。

## 触发与执行方式

### 方式 A：通过 `run_workflow` 启动自动多智能体闭环（推荐）

调用 `run_workflow` 工具，指向仓库内置编排脚本：

- `ScriptPath`: `/data/workspace/SkySentinel/.agents/workflows/verified_delivery.py`
- `Args` 示例：
  ```json
  {
    "task": "清晰描述本次需求、预期行为与验收边界",
    "profile": "zone_c_inspection",
    "build_packages": "sky_sentinel_navigation,sky_sentinel_motion",
    "require_sim": true,
    "max_rounds": 2
  }
  ```

参数说明：
- `task`（必填）：需求与目标描述。
- `profile`（可选，默认 `zone_c_inspection`）：真实仿真验收使用的 profile（`zone_c_inspection` / `zone_a_exploration` / `aws_warehouse` / `ltu_cave`）。
- `build_packages`（可选，默认 `""`）：需要增量编译的 ROS 2 包列表（逗号分隔）；为空则按需编译或跳过。
- `require_sim`（可选，默认 `true`）：是否强制要求在 `skysentinel-dev` 容器内执行隔离真实仿真闭环（Gazebo + PX4 SITL + ROS 2 + GCS）。
- `max_rounds`（可选，默认 `2`）：实测失败后总控打回开发修复的最大自动迭代轮数；超限后带着完整失败证据升级给用户。
- `reasoning_model`（可选，默认 `inherit`）：发散/强推理角色（`QA Designer`、`Implementer`、`Code Reviewer`）使用的模型档位，默认继承当前主对话所选模型；支持 `inherit` / `pro` / `flash` / `flash_lite`。
- `execution_model`（可选，默认 `flash`）：执行类角色（`Sim Verifier`，负责跑隔离验证命令与汇总报告）使用的轻量模型档位；支持 `inherit` / `pro` / `flash` / `flash_lite`（轻量/快速执行建议 `flash` 或 `flash_lite`）。

### 方式 B：终端手动直接执行底层隔离验收 CLI

在宿主机或 `skysentinel-dev` 容器内均可直接运行：

```bash
# 仅跑 L0 + L1 + L2（自动将 L2 路由到 skysentinel-dev 容器）
python3 scripts/verify_e2e_workflow.py --tiers L0,L1,L2

# 增量编译指定包 + L0/L1/L2 + 隔离真实仿真闭环（独立域 ID / 端口 / 证据目录）
python3 scripts/verify_e2e_workflow.py \
  --build-packages sky_sentinel_exploration,sky_sentinel_motion \
  --tiers L0,L1,L2 \
  --run-sim \
  --profile zone_c_inspection \
  --sim-duration-s 30 \
  --probe-cmd "python3 logs/verify/my_probe.py"
```

每次运行都会在 `logs/verify/<run_id>/` 生成：
- `report.json`：结构化机读验收报告（含每个阶段 `PASS / FAIL / BLOCKED / NOT RUN` 与日志路径）
- `report.md`：人类可读的 Markdown 验收报告
- `stage_*.log`：每个阶段的完整原始日志

## 角色边界与防“假通过”铁律

1. **总控 Agent（Coordinator / 验收官）**：
   - 不轻信开发 Agent 的口头“已修复/测试通过”。
   - 必须核对独立实测 Agent 提交的 `report.json` 路径、实际阶段 verdict、探针输出以及独立代码审查结果。
   - 任一必选阶段为 `FAIL` / `BLOCKED` / `NOT RUN`，或代码审查存在阻断项，必须打回开发 Agent 修复并重跑独立实测。
   - 超过 `max_rounds` 仍未通过时，如实汇报失败证据包，绝不勉强宣称通过。
2. **开发 Agent（Implementer）**：
   - 负责改动业务代码、增量编译及基础回归自检（L0/L1/L2）。
   - **禁止**修改 QA 验收探针或通过删除测试、放宽阈值、关闭 fail-closed 安全门禁来换取通过。
   - **禁止**擅自执行 `git commit`、`git push` 或改动无关已有修改。
3. **测试设计 Agent（QA Designer）**：
   - 与开发隔离，仅依据需求、外部接口与改动范围设计结构化验收清单和客观通过阈值。
   - 编写可执行的端到端验收探针脚本（写入 `logs/verify/<run_id>/qa_probe.py`），探针必须校验真实运行行为（而非空跑或 Mock），失败时返回非零退出码。
4. **独立实测 Agent（Sim Verifier）**：
   - **严禁修改任何业务代码**。
   - 必须通过 `scripts/verify_e2e_workflow.py`（隔离 `ROS_DOMAIN_ID`、`GCS_PORT`、`GAZEBO_MASTER_URI`）拉起真实 `skysentinel-dev` 仿真环境并执行 QA 探针，结束后确保 `sim_stop` 精准回收进程。
   - 如实汇报 `PASS / FAIL / BLOCKED / NOT RUN` 与全部证据文件路径。
5. **独立代码审查 Agent（Code Reviewer）**：
   - 只读审查 `git diff`，核查 `AGENTS.md` 架构边界（Mission 不直发控制、Perception 不碰 GT、`enable_real_control` 保持 `false`、无宽泛 `pkill`）以及是否存在放水改测试行为。
