# Validation Evidence Index

| 能力 | 运行模式 | 主要证据 | 边界 |
|---|---|---|---|
| 工业 Gazebo 场景 | Gazebo KINEMATIC / 静态 | `docs/development/images/m05-acceptance-gazebo.png` | 截图不等于动力学飞行 |
| 点云、定位与导航 | Gazebo KINEMATIC | `docs/validation/M2_Final_acceptance_report.md`, `docs/validation/m2final/demo2/rviz.mp4` | 受控场景证据 |
| 探索到导航闭环 | Gazebo KINEMATIC | `docs/validation/M3_acceptance_report.md`, `docs/validation/m3/rviz.mp4`, `docs/validation/m3/r16/rviz.mp4` | A 区限定场景 |
| 视觉感知 | Gazebo Camera Live | `docs/validation/M4_acceptance_report.md`, `docs/validation/m4/m4_eval_metrics.json` | 受控仿真样本 |
| 多目标巡检 | Gazebo KINEMATIC | `docs/validation/M5_acceptance_report.md` | 预建场景与报告 |
| PX4 SITL 巡检 | PX4 SITL | `docs/validation/Phase2_sitl_acceptance_report.md`, `docs/validation/phase2/` | 独立 SITL 运行 |
| GCS 实时事件流 | Gazebo KINEMATIC | `docs/validation/GCS-3_R3_final_validation.md`, `docs/validation/evidence/gcs3_r3/` | GCS-3 范围（`PASS`） |
| GCS-4 系统集成 | Gazebo KINEMATIC | `docs/validation/GCS-4_acceptance_report.md`, `docs/validation/evidence/gcs4/` | `PASS`（2026-12-23 Mode A 退出已闭环） |
| P2-Final 可靠性 | Gazebo KINEMATIC | `docs/architecture/SkySentinel_System_Architecture.md` | 3/3 巡检 `PASS`；10min 混合生命周期 `PASS`；连续全栈 10min 未完整验证；60min `OUT_OF_SCOPE` |
| **L4 PX4 SITL 仿真验收（2026-12-26）** | **PX4 SITL `v1.14.3`** | `docs/validation/L4_sitl_acceptance_report.md`, `docs/validation/evidence/l4_20261226/`, `docs/validation/images/l4_20261226/` | Zone C `PT1–PT5` `5/5` 零重试 `COMPLETED` + Zone A `SETTLING_ALTITUDE` 自动交接与 ULog 审计 **`PASS`**（**仿真验证，非真机验收**） |

## 2026-12-26 L4 PX4 SITL 精选轻量证据（已入库，`SHA256SUMS` 校验）

- **结构化报告与日志**（`docs/validation/evidence/l4_20261226/`，`44K`）：
  - `zone_c_l4_report_v3.json`：Zone C L4 端到端验收主报告（`verdict: "PASS"`, `duration_s: 220.42`）
  - `zone_a_ulog_audit.json`：Zone A 最新全程探索 ULog（`03_26_06.ulg`）自动审计 JSON（`pass: true`）
  - `gcs2_193ef7fa641349ce83631d66acc1ca96_inspection_report.json`：Zone C `PT1–PT5` 逐点巡检原始报告
  - `zone_c_l4_v3.log` / `final_all_ci_l2.log`：L4 与 `all-ci` / `L2` 实测终端日志
  - `SHA256SUMS`：上述全部 JSON/LOG 校验值
- **浏览器实测截图与观测图**（`docs/validation/images/l4_20261226/`，`1.3M`）：
  - `01_flight_monitor_single_camera.png`（单路「机载 RGB 相机」面板 + 实时遥测）
  - `02_zone_a_handover_ready.png`（Zone A 探索完成、`交接成功 · 可规划`）
  - `03_zone_a_direct_plan_preview.png`（交接后免手动下降直接规划成功）
  - `04_flight_logs_workbench.png`（PX4 ULog 懒加载列表与 40,000 样本多通道曲线）
  - `05_zone_c_5_points_plan.png`（Zone C `PT1–PT5` 自定义五点规划）
  - `06_zone_c_auto_inspection.png`（Zone C `PT1–PT5` 自动巡检页就绪态）
  - `07_zone_c_pt1_annotated.jpg`（`PT1` 实机机载 RGB 观测标注图）
  - `SHA256SUMS`：上述 7 张图像校验值
- **本地大体积原始文件（未入库）**：`05_01_54.ulg`（`21.38 MB`）、`03_26_06.ulg`（`92.21 MB`）及历史运行目录保留于 gitignored `logs/`。

## 大型二进制证据清单（MP4 / PDF，当前保留于 Git 主分支）

> 本仓库当前无 `gh` CLI 且未获 Release 发布授权；以下 10 个文件（合计 **`93.92 MiB`**）全部原位保留并记录校验值，外部化迁移列为 **P4** 唯一资产迁移任务。**严禁在确认外部地址可达并校验 SHA-256 一致前删除本地原文件。**

| 验收项目 | 文件位置 | 大小 | SHA-256 | 复现/生成方式 |
| --- | --- | ---: | --- | --- |
| 项目设计书 PDF | `docs/SkySentinel_Project_Design_Book_V1.0.pdf` | 3.61 MiB | `46a68fbbe64567b06913cafb3babb2b2245cc02691335a2d4efd60d001afc315` | 历史设计归档 |
| GCS 设计书 PDF | `docs/gcs/SkySentinel_GCS_Project_Design_V1.0.pdf` | 0.06 MiB | `a41ee327a55c1dd46434173a2cf52f13e53e175e7b1c6b17c211db35c0bc4764` | 历史设计归档 |
| M3 r16 连续录像 | `docs/validation/m3/r16/rviz.mp4` | 33.15 MiB | `ce40e535f524daffc034eaa921d6fbc5518dd64890548b89834f8ba2d5263619` | `scripts/m3/run.py` + RViz 录屏 |
| M3 权威录像 | `docs/validation/m3/rviz.mp4` | 31.62 MiB | `3a6b8c74871eef93c78606239584448021a22aa116bbd56b7cd837fc9ab2888b` | `scripts/m3/run.py` + RViz 录屏 |
| M2-Final demo2 | `docs/validation/m2final/demo2/rviz.mp4` | 12.16 MiB | `88f730cd341a7fb4a353a0c3d3f53844edd192d76c07af5267bd1314eacc5dfc` | `scripts/m2final/record.py` |
| M2-R1 失败轮 | `docs/validation/m2r1/live.mp4` | 5.46 MiB | `b7819d29579a900c9d5c4f7616a914c3ecaedb55f6ecb276f2379ff12dd93ddd` | `scripts/m2r1/live.py` |
| M2-R1 第 03 轮 | `docs/validation/m2r1/live03.mp4` | 3.17 MiB | `7626baa7a1a41c83d2e41d8b7744a60180352e3b0a132508b106554b11358898` | `scripts/m2r1/live.py` |
| GCS-4 Zone A 录像 | `docs/validation/evidence/gcs4/browser_demo_a_20261223/browser_demo_a_continuous_20261223.mp4` | 3.05 MiB | `b41035d199d4ffada04cb8029156ebb9b3568c131bec26c3f90448a05fee41db` | 浏览器连续演示录制 |
| GCS-4 Zone C 录像 | `docs/validation/evidence/gcs4/browser_demo_c_20261223/browser_demo_c_continuous_20261223.mp4` | 1.23 MiB | `40d8ce303d228cd29c8ac18ea3a766bfad9d1130e0e56f8632b6368b9bdaf026` | 浏览器连续演示录制 |
| M2 规划录像 | `docs/validation/m2/planning.mp4` | 0.42 MiB | `22203106412bfaa4e9b595835e9bd261174838d866051f8beb805fa582817c4c` | `scripts/m2/capture.py` |

## P4 GitHub Release Assets 迁移方案（待授权执行）

1. **前置条件**：确认仓库可见性与证据脱敏、项目所有者授权发布 Release（如 `evidence-v1.0`）、本机或 CI 具备上传权限。
2. **上传与校验**：上传上述 8 个 MP4（`90.25 MiB`）至 Release Assets，下载回本地并逐一核对上表 SHA-256。
3. **主分支瘦身**：仅在校验全部通过后，从 Git 主分支 `git rm` 上述 MP4 并在本表填入真实下载 URL；预计当前版本跟踪体积可从 `113.71 MiB` 降至约 **`23.5 MiB`**。
4. **Git 历史边界**：普通删除不影响 `.git` 历史对象（约 `128.60 MiB`）；如需缩减历史对象库，须由项目所有者另行授权执行 `git filter-repo` 或 BFG 与强推。

证据均应与报告中的 Git 版本、运行模式和验收边界一起阅读。仓库不提交凭据、Token、私有服务器地址或未经确认的远端发布资料。
