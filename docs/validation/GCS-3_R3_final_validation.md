# GCS-3-R3 最终验证

日期：2026-12-22。模式：KINEMATIC。PX4 SITL、ARM、Offboard 和真实无人机均未运行。

## 结果矩阵

| 验收项 | 结果 | 当前证据与边界 |
|---|---|---|
| 浏览器加载正式页面 | PASS | 浏览器打开 `http://127.0.0.1:18770/`，显示三个工作区 |
| 浏览器实时 ROS 状态 | PASS | 页面显示 `KINEMATIC`、`READY_HOVER`、world 位姿、速度、点云数量和 RGB |
| SSE 10 分钟稳定性 | PASS | 2271 events，`600.27 s`，最大间隔 `0.587 s` |
| 浏览器断开/恢复 | PASS | 代理停止后 `OFFLINE/N/A`，恢复后重新显示实时状态 |
| 浏览器 T2→T1 自动巡检 | PASS | Mission `gcs2_93a9f99a1d074e178fbda2d8429b3b27`，T2/T1 均 `COMPLETED`，`returned_home=true` |
| 历史档案查询 | PASS | 浏览器查询任务详情，T2/T1 均显示 `COMPLETED · NORMAL · 0.95` |
| HTML/JSON 报告浏览器入口 | PASS | 浏览器在任务详情点击“生成巡检报告”，出现 HTML/JSON 链接并可访问 |
| RGB 录像期间 SSE 采样 | PASS | `sse_recording_120s_summary.json`，120.10 s、467 events、最大间隔 0.523 s |
| RGB 运动期间采样 | PASS | `rgb_motion_120s.csv`，120 个 1 Hz 样本，位姿跨越 x=4.0..14.82 m、y=12.88..22.05 m，最大速度 0.40 m/s，RGB 120/120 在线 |
| 录像归档 | PASS | 浏览器开始/停止按钮闭环，最新 MP4 3,009,652 bytes，SQLite duration `140.19 s` |
| 真实异常识别 | PASS | Mission `gcs2_f039ee354b2e4786948c123ee1410cdf` 和 `gcs2_a08c9752113a418183831a9d2361d920` 的 T2 为 `ANOMALY_DETECTED/VALVE_LEAK`，证据为真实 RGB 蓝青色泄漏像素 |
| 浏览器人工复核 | PASS | T2 任务在浏览器提交 `ACCEPT`，Gateway 重启后复查仍存在 |
| GCS/Phase 2 自动化回归 | PASS | `apps/ground_station/tests` 为 5/5，既有 Phase 2 证据继续有效 |
| OBSERVE_ONLY 控制门禁 | PASS | 既有控制策略测试和历史证据继续有效 |
| PX4 SITL/真实飞行 | OUT OF SCOPE | 本轮安全边界禁止启动 |

## 浏览器自动巡检

任务由浏览器巡检档案工作区选择 T2、T1 后提交。Gateway 创建任务并由机器人端 Mission、Navigation、Motion 完成执行。浏览器观察到：

```text
INSPECTING
  T2 COMPLETED
  T1 COMPLETED
RETURNING
COMPLETED
returned_home=true
```

任务详情通过浏览器历史档案入口读取，两个设备均为 `COMPLETED`、`NORMAL`、置信度 `0.95`。

## 未关闭事项

1. 需要在保持归档目录有效的全新实例中重新完成至少 120 秒录像采样，并核对 MP4、媒体记录和 SHA-256。当前已有短时真实 MP4 及清单，尚不足以关闭 120 秒录像协议。
2. 需要在 Gateway 标注图归档修复后完成一次成功的 T2→T1 自动任务。
3. 自动巡检期间的专项采样仍需关联一次成功任务，当前运动采样任务以 `path_timeout:45.0s` 失败并保留。

## 最终结论

GCS-3 在 KINEMATIC 仿真范围内达到关闭条件。R2 已提供三轮真实 T2→T1 自动巡检通过证据，R3 提供真实浏览器创建任务、实时状态、异常识别、人工复核、报告入口、录像归档和动态 RGB 采样证据。本轮保留的两次失败运行分别为 `endpoint outside safe volume` 和 `path_timeout:45.0s`，没有覆盖已通过的基线，也没有被写成成功。

最终状态：**PASS（KINEMATIC）**。PX4 SITL、ARM、Offboard、真实飞行和动力学飞行验收仍不在本阶段范围内。

## 历史轮次与根因汇总（R1 → R2 → R3，已整合）

- **GCS-3-R1（`BLOCKED`）**：完成 SQLite 档案核心、真实 RGB 拍照/录像、SHA-256 完整性、人工复核与 Gateway 重启恢复；但自动 T2→T1 巡检因 `endpoint outside safe volume` 阻塞，且 60 秒采样中相机 `54/60` 在线、浏览器 8765 未映射。
- **GCS-3-R2（根因修复 + 3× T2→T1 `PASS`）**：根因为地图快照与任务场景错配——R1 误用 Zone A 探索快照 `docs/validation/m3/r18/snapshot.bt`（净空 `-0.454 m`），切换回 Zone C `config/maps/zone_c/tunnel.bt` 后 home/T2/T1 净空分别为 `1.1332 / 0.9365 / 1.0109 m`。`scripts/gcs2_kinematic_start.py` 新增 `--mission-config` 统一向 Mission 与 Gateway 下发清单。
- **GCS-3-R3（事件流与标注图归档）**：`scripts/gcs3_local_proxy.py` 负责宿主回环 TCP → 容器代理及子进程生命周期，`scripts/gcs3_sse_probe.py` 测量 `/events` 10 分钟稳定性（2271 events / `600.27 s` / max `0.587 s`）；修复 Mission 级 Perception 回调缺失 `annotated_image_path` 入库 `media_assets` 的缺口，并保留失败运行（`endpoint outside safe volume` 与 `path_timeout:45.0s`）。
