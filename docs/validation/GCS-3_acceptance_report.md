# GCS-3 巡检载荷与档案闭环验收报告

日期：2026-12-22
基线：GCS-2 `7232e5a`  运行后端：当前代码默认 `OBSERVE_ONLY`；未连接真实硬件。

## 本轮已实现

1. `apps/ground_station/gateway/archive_store.py` 建立 SQLite 持久化模型：`mission_records`、`inspection_records`、`media_assets`、`detection_results`、`review_records`、`event_records`。
2. 媒体写入使用 SHA-256 内容寻址，重复写入幂等；`integrity_scan()` 能检测文件缺失、大小或哈希不一致；报告同时输出 HTML/JSON。
3. Gateway 新增 `/api/payload/capture`、`/api/payload/record/start`、`/api/payload/record/stop`、档案查询、媒体读取、人工复核和报告接口。
4. 拍照/录像只消费 `/drone/camera/image_raw` 的新鲜 ROS 帧；识别调用复用 `/sky_sentinel/perception/inspect_device`，未把设备 ID 或 Ground Truth 注入推理。
5. 前端飞行台增加拍照归档入口，巡检档案工作区增加历史任务列表；三工作区和原型视觉结构保留。

## 静态与单元级证据

| 检查 | 结果 | 证据 |
|---|---|---|
| Python 编译 | PASS | `python3 -m compileall -q apps/ground_station/gateway tests/gcs` |
| ArchiveStore smoke | PASS | 临时 SQLite 建库、幂等媒体写入、查询和完整性扫描通过 |
| 工程一致性门禁 | PASS | `python3 scripts/check_engineering_consistency.py` |
| pytest | NOT RUN | 当前 `/usr/bin/python3` 没有 `pytest` 模块 |
| Gazebo 连续 RGB/录像 | NOT RUN | 本轮未启动或改变现有仿真状态 |
| T1/T2 真实图像识别 | NOT RUN | 需要在已核验 ROS 环境运行 Perception + Gateway 后采样 |
| 断流/恢复/重启恢复 | NOT RUN | 需要真实进程联调和浏览器证据 |

## 证据边界与阻塞项

当前提交证明了持久化和接口实现，不能据此宣称 GCS-3 最终闭环 PASS。剩余验收必须在 `skysentinel-dev` 的连续 Gazebo KINEMATIC 实例中完成：真实 RGB 采集、MP4 帧持续性、T1/T2 检测输出、人工复核、Gateway 重启后 SQLite/媒体恢复、相机断流与恢复，以及无 `/fmu/in/*` 发布者检查。PX4 SITL 和真实飞行仍不属于本报告范围。

## 复现

```bash
python3 -m compileall -q apps/ground_station/gateway tests/gcs
python3 scripts/check_engineering_consistency.py
```

实时验收完成前，GCS-3 状态为 **IN PROGRESS / NOT RUN（实时闭环）**。
