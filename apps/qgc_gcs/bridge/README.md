# SkySentinel QGC ROS 2 Bridge (`apps/qgc_gcs/bridge/`)

完全独立于 Web 端（`apps/ground_station/`）的容器内 ROS 2 Humble 桥接组件，运行于 `skysentinel-dev` 容器（`--network host`），为宿主机 Qt6 QGC 桌面地面站提供本地 IPC 与实时视频推流。

## 组件清单

1. **`qgc_ros2_bridge`**（`127.0.0.1:19450`，NDJSON JSON-RPC 2.0 + 事件推送，`skysentinel.qgc.ipc.v1`）
   - 订阅：`/sky_sentinel/motion/status`、`/sky_sentinel/navigation/map_slice`、`/sky_sentinel/mission/summary`、`/sky_sentinel/mode_a/status`、`/sky_sentinel/navigation/map_handover`、`/sky_sentinel/perception/result`。
   - **GT 严格隔离**：默认不订阅 `/sky_sentinel/gt/*`；仅当客户端显式调用 `eval.set_gt_overlay({"enabled": true})` 后按需订阅 `/sky_sentinel/gt/model_pose`（≤10 Hz 降采样）并强制附带 `evaluation_only: true`。
   - 服务代理：`/sky_sentinel/motion/command`（严格校验 `HOVER`，显式拒绝 `HOLD`）、`/sky_sentinel/motion/execute_path`、`/sky_sentinel/mission/trigger`、`/sky_sentinel/navigation/plan_route`、`/sky_sentinel/mode_a/command`、`/sky_sentinel/perception/inspect_device`、`/sky_sentinel/mapping/save_snapshot`。
   - 安全门禁硬约束：以 `MotionStatus.backend_mode` 与新鲜度（`<= 1500 ms`）为权威源，`OBSERVE_ONLY`/`UNKNOWN` 硬拒绝写控制（`REJECTED_READ_ONLY`），断流超时返回 `STALE_SOURCE`，`health_ok == false` 仅放行二次确认的 `ABORT`，内置 256 条 `idempotency_key` 去重与 `expected_map_version` 校验。
   - 严禁发布 `/fmu/in/*`、`/planning/pos_cmd` 或调用 Gazebo `/set_entity_state`。

2. **`ros2_gst_video_bridge`**（UDP RTP H.264 → `127.0.0.1:5600`）
   - 订阅 `/drone/camera/image_raw`（`RAW`）与 `/sky_sentinel/perception/annotated_image`（`ANNOTATED`），并通过 `/sky_sentinel/qgc_bridge/video_source` 响应 `video.set_source` 运行时切换。
   - **容器编解码器实测与适配**：`skysentinel-dev` 容器仅含 GStreamer 核心库（无 `gstreamer1.0-plugins-good/ugly` 插件），但内置完整 FFmpeg `libavcodec`/`libavformat`/`libswscale` + `libx264` + `rtp` 复用器。因此视频桥直接通过 `libavcodec` (`libx264`, `ultrafast`/`zerolatency`, `repeat-headers=1`) + `libavformat` (`rtp`, payload type `96`) 推送标准 UDP RTP H.264 到 `127.0.0.1:5600` 供 QGC 原生 `VideoManager` 播放（并保留 `MJPEG_RTP` 自动回退）。

## 编译与测试（`skysentinel-dev` 容器内）

```bash
docker exec skysentinel-dev bash -c '/workspace/SkySentinel/apps/qgc_gcs/bridge/scripts/build_bridge.sh'
```

## 启动命令

```bash
docker exec -it skysentinel-dev bash -c 'ROS_DOMAIN_ID=0 /workspace/SkySentinel/apps/qgc_gcs/bridge/scripts/run_bridge.sh'
```
