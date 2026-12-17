# SkySentinel M5 — 自主工业巡检业务闭环验收报告

## 1. 单元测试与 8 类异常处理验证

测试文件：`tests/m5/test_inspection_mission.py`（**3/3 PASS**）：
- **优先级调度、防重复、暂停/恢复、目标取消**：PASS
- **导航失败 (`NAVIGATION_FAILED`)**：PASS
- **图像采集/服务失败 (`CAPTURE_FAILED` + 有限重试)**：PASS
- **图像质量低后微调重采成功 (`IMAGE_QUALITY_LOW → RETRYING → COMPLETED`)**：PASS
- **识别 `UNKNOWN` 重试耗尽不误判正常 (`PERCEPTION_FAILED`)**：PASS
- **异常设备记录证据并继续后续目标 (`ANOMALY_DETECTED`)**：PASS
- **人工取消任务终态保护 (`ABORTED`)**：PASS
- **异常中断后基于 `checkpoint.json` 断点恢复且不重复执行已完成目标**：PASS

## 2. 真实 Gazebo 7 目标连续自主巡检演示结果

运行命令：`python3 /workspace/SkySentinel/scripts/run_skysentinel_mission.py --output-dir /workspace/SkySentinel/logs/m5_m6_full_mission --domain-id 68`  
归档报告：`docs/validation/m5/skysentinel_industrial_inspection_01_inspection_report.{json,md,html}`

- **任务状态**：`COMPLETED`，总耗时 **62.80 s**，**自主返航 `returned_home = true`**（返回 A 区 `(4.0, 14.0, 1.5)`）。
- **统计一致性**：`total_devices=7` = `completed_devices(6)` + `failed_devices(1)` + `skipped_devices(0)`；`abnormal_devices=3`。
- **逐台设备结果（真实 Gazebo 相机 + M4 正式感知服务，零 GT 推理依赖）**：

| 设备 ID | 期望类型 | 终态 | 视觉检出 | 状态 / 异常 | 置信度 | 读数 | 重试 | 备注 |
|---|---|---|---|---|---:|---:|---:|---|
| `T3` | `gauge` | `COMPLETED` | `gauge` | `NORMAL / NONE` | 0.937 | 2.88 MPa | 0 | 含 0.35 rad 初始偏航自动对准校正 |
| `T4` | `gauge` | `ANOMALY_DETECTED` | `gauge` | `ABNORMAL / GAUGE_OVERPRESSURE` | 0.901 | 8.85 MPa | 0 | 超限告警 + 原图/标注图保存 |
| `T2` | `valve` | `ANOMALY_DETECTED` | `valve` | `ABNORMAL / VALVE_LEAK` | 0.970 | - | 0 | 泄漏告警 + 原图/标注图保存 |
| `T1` | `valve` | `COMPLETED` | `valve` | `NORMAL / NONE` | 0.946 | - | 0 | 正常完成 |
| `T6` | `cabinet` | `ANOMALY_DETECTED` | `cabinet` | `ABNORMAL / CABINET_DOOR_OPEN_AND_ALARM` | 0.940 | - | 0 | 开门+红灯告警 + 原图/标注图保存 |
| `T5` | `cabinet` | `COMPLETED` | `cabinet` | `NORMAL / NONE` | 0.930 | - | 0 | 正常完成 |
| `T7_UNLISTED` | `unknown` | `PERCEPTION_FAILED` | `unknown` | `UNKNOWN / UNKNOWN` | 0.000 | - | 1 | 空白墙体 1 次重试后如实失败，不误判正常 |

## 3. 边界声明

- 本次演示通过正式运动学执行后端（`sky_sentinel_motion/kinematic_driver_node`）驱动无人机平滑飞行并以 `/Odometry` 反馈闭环确认到达，**未使用直接瞬移伪造到达，也未启用真实 PX4 飞行控制**（Phase 2 PX4 飞行中失效保护仍为已知阻塞项）。
