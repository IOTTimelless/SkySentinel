# SkySentinel 工业巡检报告 — `skysentinel_industrial_inspection_01`

## 1. 任务总览

| 指标 | 数值 |
|---|---|
| 任务状态 | `COMPLETED` |
| 巡检耗时 | 62.80 s |
| 自主返航 | 是 |
| 设备总数 | 7 |
| 已完成设备 | 6 |
| 检出异常设备 | 3 |
| 失败设备 | 1 |
| 跳过设备 | 0 |

## 2. 逐台设备巡检明细

| 设备 ID | 期望类型 | 生命周期终态 | 视觉检出 | 状态/异常 | 置信度 | 读数 | 重试 | 失败/诊断说明 | 证据图像 |
|---|---|---|---|---|---:|---:|---:|---|---|
| `T3` | `gauge` | `COMPLETED` | `gauge` | `NORMAL/NONE` | 0.94 | 2.88 MPa | 0 | NORMAL | `skysentinel_industrial_inspection_01_T3_try0_T3_annotated.jpg` |
| `T4` | `gauge` | `ANOMALY_DETECTED` | `gauge` | `ABNORMAL/GAUGE_OVERPRESSURE` | 0.90 | 8.85 MPa | 0 | ANOMALY_SUSPECTED | `skysentinel_industrial_inspection_01_T4_try0_T4_annotated.jpg` |
| `T2` | `valve` | `ANOMALY_DETECTED` | `valve` | `ABNORMAL/VALVE_LEAK` | 0.97 | - | 0 | ANOMALY_SUSPECTED | `skysentinel_industrial_inspection_01_T2_try0_T2_annotated.jpg` |
| `T1` | `valve` | `COMPLETED` | `valve` | `NORMAL/NONE` | 0.95 | - | 0 | NORMAL | `skysentinel_industrial_inspection_01_T1_try0_T1_annotated.jpg` |
| `T6` | `cabinet` | `ANOMALY_DETECTED` | `cabinet` | `ABNORMAL/CABINET_DOOR_OPEN_AND_ALARM` | 0.94 | - | 0 | ANOMALY_SUSPECTED | `skysentinel_industrial_inspection_01_T6_try0_T6_annotated.jpg` |
| `T5` | `cabinet` | `COMPLETED` | `cabinet` | `NORMAL/NONE` | 0.93 | - | 0 | NORMAL | `skysentinel_industrial_inspection_01_T5_try0_T5_annotated.jpg` |
| `T7_UNLISTED` | `unknown` | `PERCEPTION_FAILED` | `unknown` | `UNKNOWN/UNKNOWN` | 0.00 | - | 1 | No supported industrial equipment reliably detected in frame. | `skysentinel_industrial_inspection_01_T7_UNLISTED_try1_T7_UNLISTED_annotated.jpg` |

> 说明：视觉异常检测结果仅代表仿真视觉特征告警，不等同于真实工业设备物理故障确认。
