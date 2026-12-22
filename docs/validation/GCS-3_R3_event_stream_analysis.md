# GCS-3-R3 浏览器事件流分析

日期：2026-12-22。运行模式：KINEMATIC。浏览器入口：`http://127.0.0.1:18770/`。

## 事件链路

```text
ROS 2 topics
  -> Gateway snapshot()
  -> HTTP /events SSE
  -> gcs3_local_proxy.py
  -> Browser EventSource('/events')
  -> app.js stream.onmessage
  -> S.online / S.data / update()
```

Gateway 每 250 ms 生成一个 `snapshot`，通过 `text/event-stream` 响应发送，并在每次写入后 `flush()`。浏览器页面使用 `EventSource('/events')`，收到事件后解析 `event.data.data`，更新在线状态、位姿、点云、Motion 状态和 RGB 可用性。

## 根因与修复

早期临时方案通过 shell 后台管道维持 `socat -> docker exec -> gcs2_loopback.py`。命令会话结束后，代理生命周期不稳定。串行代理还会被长连接 `/events` 阻塞，影响 HTML、脚本、相机帧和 REST 请求。

`scripts/gcs3_local_proxy.py` 现在负责代理生命周期，并为每个浏览器 TCP 连接启动独立线程和独立容器转发子进程。浏览器关闭连接时，子进程被终止。

## 实测证据

| 项目 | 结果 | 证据 |
|---|---|---|
| SSE 内容类型 | PASS | `text/event-stream` |
| SSE 10 分钟连续接收 | PASS | `docs/validation/evidence/gcs3_r3/sse_10min_summary.json`，2271 events，600.27 s |
| 事件数 | 2271 | 持续 `600.27 s` |
| 平均事件间隔 | 0.264 s | 10 分钟探针 |
| 最大事件间隔 | 0.587 s | 10 分钟探针 |
| 浏览器初始在线状态 | PASS | 页面显示 `KINEMATIC`、实时位姿、点云和 RGB |
| 代理断开反馈 | PASS | 约 3.2 s 后页面显示 `OFFLINE` 并清空实时数据 |
| 代理恢复重连 | PASS | 约 3.5 s 后页面恢复 `KINEMATIC`、位姿、点云和 RGB |

## 运行边界

本轮只验证本地回环访问。代理绑定 `127.0.0.1`，未向公网暴露 Gateway。页面实时数据来自 ROS 2 Gateway 快照，未使用原型模拟状态。

10 分钟事件流稳定性和浏览器断开恢复已经通过。2026-12-22 通过真实浏览器开始和停止录像，最新媒体记录持续约 140.19 s，文件大小 3,009,652 bytes。浏览器按钮状态随 Gateway `recording` 快照切换，停止后恢复为可开始。Gateway 重启后页面先显示 `OFFLINE/N/A`，重新连接后恢复真实 ROS 状态。

本轮还发现并修复 Mission 级 Perception 回调的标注图归档缺口。识别节点已生成的 `annotated_image_path` 现在由 Gateway 一并写入 `media_assets`。修复后尚未重新完成一轮成功 T2→T1 任务，因此该修复的自动任务端到端证据仍待补充。
