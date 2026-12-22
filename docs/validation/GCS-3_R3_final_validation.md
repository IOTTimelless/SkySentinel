# GCS-3-R3 最终验证

日期：2026-12-22。模式：KINEMATIC。PX4 SITL、ARM、Offboard 和真实无人机均未运行。

## 结果矩阵

| 验收项 | 结果 | 当前证据与边界 |
|---|---|---|
| 浏览器加载正式页面 | PASS | 浏览器打开 `http://127.0.0.1:18769/`，显示三个工作区 |
| 浏览器实时 ROS 状态 | PASS | 页面显示 `KINEMATIC`、`READY_HOVER`、world 位姿、速度、点云数量和 RGB |
| SSE 10 分钟稳定性 | PASS | 2271 events，`600.27 s`，最大间隔 `0.587 s` |
| 浏览器断开/恢复 | PASS | 代理停止后 `OFFLINE/N/A`，恢复后重新显示实时状态 |
| 浏览器 T2→T1 自动巡检 | PASS | Mission `gcs2_93a9f99a1d074e178fbda2d8429b3b27`，T2/T1 均 `COMPLETED`，`returned_home=true` |
| 历史档案查询 | PASS | 浏览器查询任务详情，T2/T1 均显示 `COMPLETED · NORMAL · 0.95` |
| HTML 报告生成 | PASS | Gateway 返回该 Mission 的 HTML 报告路径 |
| RGB 状态采样 | PARTIAL | `rgb_idle_120s.csv` 与 `rgb_recording_120s.csv` 已保存，采样中存在 age 峰值，需结合完整录像重新复验 |
| 录像归档 | PARTIAL PASS | 首次停止因旧运行目录已清理而失败。重新确认归档目录有效后，Gateway 生成 `1,610,059` bytes MP4，SHA-256 见 `recording_manifest.json`。浏览器停止按钮状态仍需修复，最终停止动作通过同一 Gateway API 完成。 |
| 真实异常识别 | NOT RUN | 当前 T1/T2 浏览器任务均为真实 `NORMAL`，未取得可观察 `ABNORMAL` 样本 |
| 浏览器人工复核 | NOT RUN | 没有真实异常记录可供浏览器复核 |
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
2. 需要让真实可观察异常出现在 RGB 中，取得原始图像、标注图像、`ABNORMAL` 识别结果和浏览器人工复核记录。
3. 需要补齐运动期间与自动巡检期间的 RGB 专项采样。当前 CSV 主要覆盖空闲状态和已完成任务后的运行状态，不能替代运动采样。

因此本轮 GCS-3 状态仍为 **BLOCKED**，不能进入 GCS-4。
