# Validation Evidence Index

| 能力 | 运行模式 | 主要证据 | 边界 |
|---|---|---|---|
| 工业 Gazebo 场景 | Gazebo KINEMATIC / 静态 | `docs/development/images/m05-acceptance-gazebo.png` | 截图不等于动力学飞行 |
| 点云、定位与导航 | Gazebo KINEMATIC | `docs/validation/M2_Final_acceptance_report.md`, `docs/validation/m2final/demo2/rviz.mp4` | 受控场景证据 |
| 探索到导航闭环 | Gazebo KINEMATIC | `docs/validation/M3_acceptance_report.md`, `docs/validation/m3/rviz.mp4` | A 区限定场景 |
| 视觉感知 | Gazebo Camera Live | `docs/validation/M4_acceptance_report.md`, `docs/validation/m4/m4_eval_metrics.json` | 受控仿真样本 |
| 多目标巡检 | Gazebo KINEMATIC | `docs/validation/M5_acceptance_report.md` | 预建场景与报告 |
| PX4 SITL 巡检 | PX4 SITL | `docs/validation/Phase2_sitl_acceptance_report.md`, `docs/validation/phase2/` | 独立 SITL 运行 |
| GCS 实时事件流 | Gazebo KINEMATIC | `docs/validation/GCS-3_R3_final_validation.md`, `docs/validation/evidence/gcs3_r3/` | GCS-3 范围 |
| GCS-4 系统集成 | Gazebo KINEMATIC | `docs/validation/GCS-4_acceptance_report.md` | 长时运行、三轮演示和恢复矩阵仍 `NOT RUN` |

证据均应与报告中的 Git 版本、运行模式和验收边界一起阅读。仓库不提交凭据、Token、私有服务器地址或未经确认的远端发布资料。
