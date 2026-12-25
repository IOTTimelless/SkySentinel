# SkySentinel 独立 QGC 桌面端地面站 (`apps/qgc_gcs/`)

本目录承载基于 **QGroundControl (QGC) + Qt6** 的 SkySentinel 工业管廊自主巡检**独立桌面地面站**，用于无 GPS 室内/工业管廊场景下的实时态势监控、Zone A 探索交接、Zone C 多目标巡检调度、视觉异常复核与本地归档。

---

## 1. 定位与架构边界

1. **完全独立于 Web 地面站**：本目录不依赖、不耦合 `apps/ground_station/`（Web 前端、Gateway、contracts 及 SQLite 数据库均完全隔离）。
2. **宿主机 / 容器解耦部署**：
   - **容器侧（`skysentinel-dev`，ROS 2 Humble）**：运行独立 C++17 `qgc_ros2_bridge` 与 `ros2_gst_video_bridge`，直接链接 `drone_ws/install/sky_sentinel_msgs`，不新建第二个 ROS 2 工作空间，不修改 `drone_ws/src/` 与只读 Underlay。
   - **宿主机侧（Qt6 + QGC `custom/` 插件）**：通过零第三方依赖的本地回环 TCP NDJSON 协议（`127.0.0.1:19450`，`skysentinel.qgc.ipc.v1`）连接 Bridge，并通过 UDP `127.0.0.1:5600`（或回退 MJPEG）接收机载视频流。
3. **`Motion` 唯一运动控制源**：
   - QGC 侧通过编译期 + 运行期双锁禁用原生 MAVLink 写控制、Guided 与摇杆控车入口。
   - Bridge 严禁创建 `/fmu/in/*`、`/planning/pos_cmd` 发布器或调用 Gazebo `/set_entity_state`；所有运动/任务操作必须经由 `sky_sentinel_msgs` 类型化服务并受三模式（`OBSERVE_ONLY` / `KINEMATIC` / `SITL_CONTROL`）与 `enable_real_control=false` 门禁保护。
4. **Ground Truth 严格隔离**：GT 仅作为默认关闭的评估可视化叠加层（`eval.gt_pose`，带 `evaluation_only: true` 标记与 UI 水印），严禁作为定位、导航、控制或视觉感知输入。
5. **Zone A / Zone C 显式隔离**：探索与巡检显式校验 `map_version` 与任务配置，禁止将 A 区地图误用于 C 区巡检。

---

## 2. 系统通信拓扑

```mermaid
flowchart LR
  subgraph Host["宿主机 (Qt6 QGC Desktop)"]
    UI["QGC Custom HUD (QML)<br/>5 区域工业暗色界面 + Local ENU 2D 画布"]
    Core["SkySentinel QGC Custom Plugin (C++17)<br/>SafetyGate / Vehicle / Mission / Archive SQLite"]
    UI <--> Core
  end

  subgraph Container["skysentinel-dev 容器 (ROS 2 Humble)"]
    Bridge["qgc_ros2_bridge (C++17 rclcpp)<br/>三模式门禁 / 幂等 / GT 按需隔离"]
    VBridge["ros2_gst_video_bridge<br/>RAW / ANNOTATED 源切换"]
    ROS2["SkySentinel ROS 2 后端<br/>Motion / Mission / Navigation / Exploration / Perception / Mapping"]
    Bridge <--> ROS2
    VBridge <-- "image_raw / annotated_image" --> ROS2
  end

  Core <== "TCP 127.0.0.1:19450<br/>NDJSON JSON-RPC 2.0 (v1)" ==> Bridge
  VBridge -- "UDP RTP H.264 :5600 (或 MJPEG 回退)" --> UI
```

---

## 3. 目录结构

| 路径 | 职责 |
|---|---|
| `proto/` | 共享 IPC 契约文档 [`skysentinel_ipc_v1.md`](proto/skysentinel_ipc_v1.md) 与纯 C++17 头文件 [`include/skysentinel_ipc/protocol.hpp`](proto/include/skysentinel_ipc/protocol.hpp) |
| `bridge/` | 容器内独立 ROS 2 桥接进程（`qgc_ros2_bridge`）与视频桥（`ros2_gst_video_bridge`） |
| `custom/` | QGC 官方 Custom Plugin 覆写层（核心插件、安全门禁、Local ENU 2D 画布、巡检/探索模型、独立 SQLite 归档、5 区域 QML HUD） |
| `tests/` | 离线单元测试套件（不依赖真机或在线网络） |
| `upstream/` | 只读 QGC 上游源码（由 `.gitignore` 忽略，不提交主仓） |
