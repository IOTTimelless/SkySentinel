# SkySentinel（天哨）桌面端与 Web 地面站完整使用指南

> 适用范围：基于 QGroundControl v5.0.8 深度定制的全中文桌面地面站（`SkySentinelGCS`）与 Web 地面站（`http://127.0.0.1:8769`），配合 ROS 2 Humble、PX4 SITL、Gazebo Classic 11 与 RViz2 一键联动运行。  
> 安全声明：本系统默认 `enable_real_control=false`，且桌面端编译期永久锁定直发 MAVLink 写控制；所有运动指令均经由 `SafetyGatedCommandController` → `qgc_ros2_bridge` → `sky_sentinel_motion` 安全门禁执行，严禁连接实机飞行。

---

## 一、系统总体运行架构

执行仓库根目录 `./start.sh` 后，宿主机与 `skysentinel-dev` 容器协同拉起全部组件：

| 组件 | 运行位置 | 端口 / 协议 | 职责说明 |
|---|---|---|---|
| **SkySentinelGCS（QGC 桌面地面站）** | 宿主机（Qt 6.8.3 / X11） | 连接 `127.0.0.1:19450` | 全中文工业 HUD、局部 ENU 2D 栅格图、国内高德在线底图（标准/卫星/路网）、安全门禁、巡检/探索/复核面板 |
| **Web 地面站（Gateway + 前端）** | `skysentinel-dev` 容器 | `http://127.0.0.1:8769` | 7 页签 Web 指挥端（飞行监控、任务规划、自主探索、自动巡检、巡检档案、飞行日志、系统管理） |
| **QGC ROS 2 桥接 & 视频推流** | `skysentinel-dev` 容器 | TCP `127.0.0.1:19450` / RTP `udp://127.0.0.1:5600` | NDJSON JSON-RPC 2.0 桥接 ROS 2 话题/服务；FFmpeg `libx264` 推流 `RAW`/`ANNOTATED` 视频 |
| **PX4 SITL + ROS 2 业务栈** | `skysentinel-dev` 容器 | 动态 `ROS_DOMAIN_ID`（如 `zone_c` 为 `204`） | Motion 运动控制、Navigation 分层规划、Perception 视觉检测、Mission 巡检调度 |
| **Gazebo 3D 客户端 & RViz2** | `skysentinel-dev` 容器（X11 透传宿主机显示） | 绑定实例 `GAZEBO_MASTER_URI` 与 `ROS_DOMAIN_ID` | 三维物理仿真视窗与 ROS 2 传感器/轨迹/任务可视化 |

---

## 二、一键启动与停止流程

### 2.1 前置条件检查

1. 宿主机已登录图形桌面（如 `DISPLAY=:1`），并已启动 Docker 容器 `skysentinel-dev`：
   ```bash
   docker ps --filter name=skysentinel-dev
   ```
2. 如桌面端尚未编译，执行一次增量构建即可：
   ```bash
   ./apps/qgc_gcs/scripts/build_qgc.sh
   ```

### 2.2 一键启动全部组件

在仓库根目录 `/data/workspace/SkySentinel` 下执行：

```bash
./start.sh
```

**典型启动过程（约 30 秒全部就绪）：**

1. **宿主机入口校验与 X11 授权**：检测 `skysentinel-dev` 容器状态，自动执行 `xhost +local:docker` 透传宿主机显示。
2. **容器侧依赖校验与常驻 Gateway 启动**：核验只读 Underlay（`/workspace/mid360-uav-sim`）与 Overlay 编译产物，启动 Web 地面站服务（`http://127.0.0.1:8769`）。
3. **自动拉起默认场景（`zone_c_inspection` / `SITL_CONTROL`）**：等待 Gazebo、PX4 SITL、7 路传感器与定位数据源及 5 个核心 ROS 2 服务全部 `READY 100%`。
4. **启动 QGC ROS 2 桥接与视频推流**：自动从 `/api/runtime/status` 读取当前场景的 `ROS_DOMAIN_ID`（如 `204`），拉起 `qgc_ros2_bridge`（`127.0.0.1:19450`）与 `ros2_gst_video_bridge`（`udp://127.0.0.1:5600`）。
5. **拉起 Gazebo 3D 窗口与 RViz2**：自动读取当前实例的 `GAZEBO_MASTER_URI` 与 `ROS_DOMAIN_ID`，在宿主机桌面弹出三维仿真与 RViz2 窗口。
6. **预置中文与国内地图配置并启动 `SkySentinelGCS`**：自动写入简体中文（`qLocaleLanguage=58`）、国内高德地图（`CustomURL`）及合理初始窗口尺寸，弹出全中文桌面地面站。

**常用启动参数：**

| 命令 | 说明 |
|---|---|
| `./start.sh` | 一键启动全部组件（默认 `zone_c_inspection` 场景 + Web + Gazebo + RViz2 + QGC 桌面端） |
| `./start.sh --profile zone_a_exploration` | 以 **A 区自主探索**（Mode A / FUEL）场景启动全套组件 |
| `./start.sh --profile aws_warehouse` | 以 **AWS 工业仓储**场景启动 |
| `./start.sh --profile ltu_cave` | 以 **LTU 复杂洞穴**场景启动 |
| `./start.sh --no-autostart` | 仅拉起常驻 Gateway、QGC 桥接与桌面地面站，稍后在 Web「系统管理」中手动选场景 |
| `./start.sh --no-qgc` | 仅启动 Web 地面站与仿真栈，不拉起 QGC 桌面端 |
| `./start.sh --no-gui-tools` | 不额外打开 Gazebo 3D 客户端与 RViz2 窗口（节省 CPU/GPU 资源） |
| `./start.sh --headless` | 纯无头模式，仅运行后端仿真与 Web 服务 |

### 2.3 一键安全停止

```bash
./stop.sh
```

脚本按独立进程组（PGID）精确逆序回收 `SkySentinelGCS` → `RViz2` → `Gazebo 3D` → `QGC ROS 2 桥接` → 活跃仿真场景 → 常驻 Gateway，不使用宽泛 `pkill`/`killall`，并完整保留历史巡检档案与运行日志。

---

## 三、桌面地面站（SkySentinelGCS）全中文功能与操作说明

`SkySentinelGCS` 采用五区工业暗色 HUD 布局，全部界面与 QGC 原生菜单均已中文化，并内置**室内局部 ENU 占据栅格地图**与**国内高德在线地图**无缝切换。

### 3.1 默认主视图：局部 ENU 2D 占据栅格地图

启动后默认进入工业管廊局部视图，直接订阅 `/sky_sentinel/navigation/map_slice` 实时绘制红色障碍墙、深蓝可通行区域、无人机实时位姿箭头与相机视场角扇形。

![SkySentinelGCS 全中文主界面与工业管廊局部栅格地图](images/qgc_01_local_enu.png)

**界面五区操作说明：**

1. **顶部安全遥测栏**：
   - 左侧显示品牌标识、安全锁状态（`实机控权锁定 | 禁止直发 MAVLink`）、`桥接：已连接` 链路胶囊与运行权限徽章（`SITL 飞控仿真` / `运动学仿真模式` / `只读观察模式`）。
   - 中部实时展示 `飞行状态`、`地图版本哈希（前 8 位）`、`健康度`、`视觉里程计（EKF-EV）` 以及 `局部坐标(ENU)`、`地速`、`距目标`、`航向差`。
   - 最右侧为常驻红色 **`紧急中止`** 按钮（采用**两步防误触确认**：首次点击变为「确认紧急中止！」并弹出「取消」按钮，二次点击下发带 `operator_confirmed=true` 的 `ABORT`）。
2. **左上悬浮地图切换条**：
   - 支持在 **`局部栅格`**、**`高德标准地图`**、**`高德卫星影像`**、**`高德路网`** 之间一键切换。
   - 局部模式下提供 **`跟随机身：开/关`**、**`居中机身`**、**`栅格：显/隐`** 及 **`真值评估(GT)：开/关`**。
3. **左侧快捷飞行工具条**：
   - 提供 **`起飞`**、**`悬停`**、**`暂停`**、**`继续`**、**`降落`**、**`地图快照`**，所有动作均经安全门禁调用 ROS 2 `MotionCommand.srv`。
4. **左下机载视频画中画**：
   - 展示 H.264 RTP 推流通道（`udp://127.0.0.1:5600`），可一键在 **`原始`**（原始 RGB 相机）与 **`标注`**（AI 设备检测框叠加画面）间切换，并支持 **`放大 / 缩小`**。
5. **底部 5 阶段安全中止时间轴与门禁回执栏**：
   - 实时高亮当前中止状态机阶段（`正常待命` → `任务已中止` → `请求控权交接` → `等待飞控确认` → `安全退出完成`），右侧实时反馈每一条指令的门禁拦截原因或执行回执。

---

### 3.2 国内在线地图：高德标准矢量地图与卫星影像

在顶部悬浮地图切换条点击 **`高德标准地图`**、**`高德卫星影像`** 或 **`高德路网`**，地面站自动切换至国内高德公开在线瓦片源（无需翻墙、无需 Token），自动清除旧瓦片缓存并锁定中国示范区视角，防止仿真 PX4 默认苏黎世 GPS 坐标拉偏地图。鼠标左键可拖拽漫游、滚轮缩放，点击 **`定位中国示范区`** 可一键回中。

#### 高德标准地图（中文街道与地标标注）

![SkySentinelGCS 国内高德标准中文矢量地图](images/qgc_02_amap_street.png)

#### 高德卫星影像（高清实景遥感底图）

![SkySentinelGCS 国内高德卫星影像](images/qgc_03_amap_satellite.png)

---

### 3.3 右侧工业管廊作业面板（巡检 / 探索 / 异常复核）与 GT 离线评估

右侧抽屉支持折叠展开，分为 3 个作业页签：

- **自动巡检**：显示当前任务编号、执行状态、已完成/异常/失败统计及设备巡检队列，支持 **`开始`** / **`暂停`** / **`继续`** / **`取消`**。
- **自主探索**：显示 Mode A（FUEL）探索状态、覆盖率、前沿点数量与地图交接参数（作业区域、地图版本、最小安全净空），支持 **`开始探索`**、**`取消`**、**`释放控权`** 及 **`保存版本化地图快照`**（展示 SHA-256 校验码）。
- **异常复核**：读写桌面端独立 SQLite 感知档案，支持人工标注 **`确认异常`** / **`误报忽略`** / **`申请复检`**，并支持一键 **`导出报告`** 生成全中文 HTML 巡检报告。

点击地图条 **`真值评估(GT)：开`** 后，系统才会按需订阅 `/sky_sentinel/gt/model_pose` 并弹出醒目的紫色隔离水印 **`仅用于离线评估 / 真值参考轨迹（严禁参与控制）`**；同时左下角视频框可切至 **`标注`** 通道查看 AI 识别画面：

![自主探索面板、GT 离线评估隔离水印与标注视频通道](images/qgc_04_explore_and_gt.png)

---

### 3.4 QGC 原生全中文系统菜单

点击左上角图标可打开 QGC 原生菜单（**`航线规划`**、**`分析工具`**、**`飞行器配置`**），所有原生菜单与系统设置页均已通过简体中文语言包与补充翻译器完整汉化：

![QGC 原生全中文系统菜单](images/qgc_05_chinese_menu.png)

---

## 四、Web 地面站（`http://127.0.0.1:8769`）功能与操作指南

在浏览器中打开 `http://127.0.0.1:8769` 即可访问 Web 指挥端，顶部导航栏包含 7 大核心功能模块：

### 4.1 飞行监控（2D / 3D 实时监控）

展示 2D 占据栅格/点云平面图与 3D 视角（带 Iris Mid-360 三维无人机网格），右侧集成机载 RGB 相机实时画面（支持 `拍照归档`、`开始录像`、`停止录像`）与遥测仪表盘，底部提供 `起飞`、`悬停`、`暂停`、`恢复`、`取消航线`、`降落` 快捷控制条，并支持 `地图 / 分屏 / 相机 / 画中画` 四种视图布局。

![Web 地面站 飞行监控 2D 实时视图](images/web_01_flight_monitor_2d.png)

![Web 地面站 飞行监控 3D 视角](images/web_02_flight_monitor_3d.png)

### 4.2 任务规划（三维切片选点与航线预演）

支持按切片高度（如 `1.05 – 2.31 m`）查看三态体素可通行区，支持地图点选或点击 **`+ 当前位置`** 添加航点、拖拽微调、安全净空（`0.45 m`）实时校验、`规划预览`、`预览返航` 与 `确认执行`。

![Web 地面站 任务规划与航点校验](images/web_03_mission_planning.png)

### 4.3 自主探索与自动巡检

- **自主探索**：在 `zone_a_exploration` / `aws_warehouse` / `ltu_cave` 场景下支持自主探索、区域覆盖及矩形/多边形探索边界绘制；当前处于 `zone_c_inspection` 时自动防误操作并引导切换至 A 区。
- **自动巡检**：绑定目标场景巡检点列表并下发多目标自主巡检任务。

![Web 地面站 自主探索与边界绘制](images/web_04_exploration.png)

### 4.4 巡检档案与报告导出

自动归档历次巡检任务、设备检测置信度、原始图像与 AI 标注图像，支持按状态筛选（已完成/已中断/失败）及一键 **`生成巡检报告`**。

![Web 地面站 巡检档案详情与双图对比](images/web_05_archive_detail.png)

### 4.5 系统管理与运行生命周期

支持在 4 个仿真场景（`AWS 工业仓储`、`LTU 复杂洞穴`、`A区自主探索`、`C区工业巡检`）之间一键切换或重启，实时展示 6 阶段启动进度与 10 项核心 ROS 2 数据源健康状态。

![Web 地面站 系统管理与场景切换](images/web_06_system_management.png)

---

## 五、RViz2 与 Gazebo 联动可视化

执行 `./start.sh` 后，除双地面站外还会自动在桌面拉起 **RViz2**（加载 `skysentinel_full_mission.rviz`，显示工业网格、TF、规划路径、巡检目标与诊断标记）与 **Gazebo 3D 客户端**（连接当前实例 `GAZEBO_MASTER_URI`，无 GPU 直通的容器环境自动回退软件 OpenGL 渲染）：

![RViz2 任务与传感器可视化窗口](images/rviz2_mission_view.png)

---

## 六、本次联调实测清单与已知注意事项

### 6.1 实测通过项汇总（2026-12-25）

| 测试维度 | 测试项 | 结果 | 实测证据 |
|---|---|---|---|
| 一键生命周期 | `./stop.sh` → `./start.sh` 全栈拉起与精确回收 | **PASS** | 停止 48s 零残留；启动 31s 全栈 READY 100% |
| 桌面端中文化 | QGC 自定义 5 区 HUD + 原生顶栏/菜单全简体中文 | **PASS** | 无重启弹窗，所有自定义与原生菜单均已汉化 |
| 国内地图接入 | 高德标准矢量地图、高德卫星影像、高德路网切换与回中 | **PASS** | 在线瓦片 HTTP 200，中文地标与高清卫星影像正常渲染 |
| 局部栅格地图 | `/sky_sentinel/navigation/map_slice` QoS 修复与实时渲染 | **PASS** | 消除 `DURABILITY_QOS_POLICY` 警告，管廊地图与机身位姿实时更新 |
| QGC Bridge RPC | `hello`、`heartbeat`、`video.set_source`、`eval.set_gt_overlay`、`navigation.plan_route`、安全门禁拦截 `HOLD` | **PASS** | 路径规划返回 19 航点（净空 `0.429 m`）；`HOLD` 被拦截返回 `INVALID_COMMAND` |
| 单元测试 | QGC 5 套 QtTest + Bridge 2 套 CTest | **PASS** | QtTest 5/5（`0.68s`）、CTest 2/2（`0.05s`）全部通过 |
| Web 地面站 | 飞行监控、任务规划、自主探索、自动巡检、巡检档案、系统管理 | **PASS** | 6/7 页面功能正常，0 console error，0 4xx/5xx 报错 |

### 6.2 已知现象与使用注意事项

1. **Web 地面站「飞行日志」超大 ULog 并发解析耗时较长**：
   - 实测中历史日志目录存在 `568.9 MiB` 的超大 `.ulg` 文件，打开「飞行日志」页签默认自动选中最新大日志并发起多路 `/api/flight-logs/.../series` 解析请求，会导致页面曲线加载缓慢或阻塞后续小日志查询；建议定期清理 `logs/runtime/` 下超大旧 `.ulg` 文件或在正在重构的 Web 日志模块中优化大文件懒加载/取消机制。
2. **容器无 GPU 直通时 Gazebo 3D 软渲染较慢**：
   - 当 `skysentinel-dev` 未挂载宿主机 `/dev/dri` 时，`start.sh` 会自动以 `LIBGL_ALWAYS_SOFTWARE=1` 启动 `gzclient`，首次加载三维模型需等待数秒；若仅需使用桌面端与 Web 地面站，可执行 `./start.sh --no-gui-tools` 降低宿主机 CPU 占用。
3. **仿真环境默认 GPS 坐标说明**：
   - PX4 SITL Gazebo 默认模拟苏黎世 GPS 坐标，工业管廊导航实际基于无 GPS 局部 ENU 坐标系；在桌面地面站切换至国内高德底图时，系统会自动解除对仿真海外 GPS 的居中锁定并定位至中国示范区，方便国内地图浏览与演示。
