# GCS 2.1 飞行数据分析与 Web 地面站验收

日期：2026-12-24。基线：main / b8f791f。环境：skysentinel-dev，ROS 2 Humble、Gazebo Classic，既有只读 mid360-uav-sim Underlay，KINEMATIC 隔离仿真。运行工作区还含用户原有 Navigation 交接等待 18→35 秒和前端两处交互修改，运行结果对应当时工作树。

**最终验收结论：PASS（KINEMATIC 仿真验证范围，Release Candidate 封板完成）。** 本阶段全部必选门禁（干净隔离 Git worktree 构建、L0/L1/L2/L3、Resident Gateway / Bridge 闭环、多分辨率浏览器验收及 Flight Log 独立提交）均已通过；`L4 PX4 SITL`、真实硬件、原始 rosbag 对比与新容器复现不属于本次封板强制条件，保持真实 `NOT RUN` 状态。

## 交付与验证矩阵

| 验收项 | 结果 | 证据与范围 |
|---|---|---|
| 正式飞行分析工作区与独立 CLI | PASS | `gateway/flight_log.py`、`frontend/js/flight_log.js`、`app.js`（`947940a` 已独立接入并验证语法）；真实 ULog、M0.6.2 JSONL、运行遥测 |
| 实时遥测 | PASS（受测 KINEMATIC） | 实际仓储任务接收频率 19.9137 Hz，姿态、速度、位置、运行时长来自反馈；无源数据 N/A |
| 日志原文件归档、检索、SHA、CSV/JSON 导出 | PASS | 浏览器与 `18821` 在线实测：13 份日志，`raw` / `format=csv` / `format=json` 均返回 `Content-Disposition: attachment` 可读文件名；新增 `sess-4`/`sess-5`/`sess-6` 与 ULog `5a403707` 均 `SHA-256: True` |
| 64 MiB 真实大日志导出与 SHA 性能 | PASS | `1e3cb5bc`（`63.9 MiB` JSONL）HTTP CSV 导出（3 通道/2000 点）`504,379 bytes / 2.246 s`；SHA-256 校验 `0.045 s`；流式逐行解析 |
| 崩溃孤立 JSONL 自动恢复 | PASS（单测） | `FlightLogs.recover_orphans()` 按 `.jsonl.lock` PID 跳过活跃写入者，自动恢复死锁/无锁孤立日志并容错跳过截断尾行（`test_flight_log.py` 7/7 通过） |
| Zone A 交接退避与重试加固 | PASS（真实 Gazebo） | `route_planner_node.py` 增加探测失败 1.0 s/0.5 s 退避及 `CAPTURING` 瞬时超时最多 2 次重试；两轮真实 Gazebo 重跑均成功交接（16.74 s 净空 0.391 m；12.22 s 净空 0.387 m），未再出现 OctoMap 5 Hz 饱和超时（用户原有 `18.0 -> 35.0` s 修改已原样保留在工作区未提交） |
| Flight Log 真实浏览器全项验收（含停止后访问） | PASS | Chromium 访问 `127.0.0.1:18821`（`IDLE`/仿真停止态）：13 份历史日志列表与详情、SHA-256 校验、6 通道曲线与统计、时间范围筛选与恢复、游标拖拽与播放/暂停、3D 历史轨迹回放（`world`）、导出链接与文件名、PX4 ULog（539 字段）、刷新重入均 PASS；0 JS errors |
| 全工作区多分辨率布局与裁剪修复 | PASS | `41f38fd` 修复 `.fl-log-row` 与 `.health-table` 换行及列宽；Chromium 实测 `1280×800`、`1440×900`、`1920×1080` 下 `飞行分析`、`系统管理`、`飞行监控`、`任务规划` 均无裁剪、无水平溢出、0 JS errors（`zone_a_exploration` 与 `service_missing:mission_trigger` 均正常换行显示） |
| 时间、坐标系、曲线与统计 | PASS（受测字段） | ULog NED、ROS world；记录明确时间域/单位；不同频率配对需匹配坐标系及单位，缺失配对时 N/A |
| 历史轨迹与事件回放 | PASS（受测范围）/ PARTIAL | 独立只读历史地图、播放/暂停/倍速、轨迹和事件已通过浏览器实测；完整 Mission 自动规划路径时序及媒体时间联动留待后续迭代 |
| 结构化诊断 | PASS（受测运行事件） | 运行状态、搜索、导出，见 `diagnostic_events.png` 与浏览器 `系统管理` 实测 |
| Zone C 自动巡检（含从 Zone A 切换） | PASS | 最新回归 `sess-5-2a066028` / `gcs2_6b93f80f0682404dbfafa44546d0ab41`：`T2`/`T1` 均 `COMPLETED`、`returned_home=true`、日志 `c8e092a9`（3,353,350 B）SHA `True` |
| Zone A 自主探索、交接、同场景任务 | PASS | 最新回归 `sess-4-58199396` / `gcs2_1f6e4a51dfee4a5292b4c4e1636b74bd`：覆盖率 91.67%、12.22 s `READY`（净空 0.387 m）、2 航点规划 `feasible=true`、`PT1`/`PT2` 均 `ARRIVED`、`COMPLETED`、`returned_home=true`、日志 `538170a4`（2,595,370 B）SHA `True` |
| 外部 AWS 仓储场景切换与就绪 | PASS | `sess-6-55ca3d54`：从 Zone C `SWITCH → READY`（7/7 数据源、4/4 服务在线），`STOP → IDLE`，日志 `1e5a5ef0` SHA `True` |
| 浏览器启动至停止、停止后分析 | PASS（受测连续流程） | 真实 Chromium 连续记录，未剪辑，见下方录像 |
| L3 独立烟测（Resident Gateway / Bridge） | PASS | `9622282` 对齐 `scripts/run_tests.sh --tier L3` 至 Resident Gateway / Bridge 架构；隔离 worktree 实测 `zone_c_inspection` 7s 进入 `READY`，`gateway_ok=true`、`required_sources=7/7`、`required_services=5/5`、`/api/flight-logs` HTTP 200，受控 `STOP → IDLE`，0 孤儿进程 |
| 隔离 Git worktree 干净检出验证（L0/L1/L2/L3） | PASS | `/tmp/skysentinel-rc-verify` detached `HEAD`：Overlay 10/10 包从零构建 12.8s；L0 PASS、L1 34 文件 / 200 passed、L2 43 passed (12.67s)、L3 PASS (7s) |
| 原始 rosbag、同步 GT/LIO 对比 | NOT RUN（非 RC 强制项） | 缺少本轮可核实的同步评价样本；JSONL 解析保留参考点与时间域 |
| 新容器复现 | NOT RUN（非 RC 强制项） | 已有 Underlay 环境可用 |
| L4 PX4 SITL 控制和真实硬件 | NOT RUN（非 RC 强制项） | 使用历史真实 ULog 离线复验；未启动 PX4、未授权飞行 |

## 真实运行证据

证据根目录为仓库本地 logs/gcs21_validation/，运行产物保持 Git 忽略。下表 ID 为真实运行或自动归档 ID，可在采样、Gateway 档案与对应日志中交叉核查。

| 场景 | 运行实例 / 任务 | 结果及归档 |
|---|---|---|
| Zone C | sess-1-6604e463 / gcs2_083fbb388b7d433bb6c1fe47af6f5582 | T2、T1 完成并返航；07cccbdd2ffa4ecd9e613912548f1500，208.835 s、18,457,024 bytes、0 dropped、SHA PASS |
| Zone A 首次 | sess-2-91067aea | 2D coverage 100%，探索结束；handover timed out during PROBING；octomap_binary 单独调用 15 s 未返回 |
| Zone A 复验 | sess-1-5aa178a6 / gcs2_a5fb5428976c44d2b8213c05965a62cc | 2D coverage 95.56%，READY，交接净空 0.287115 m；航点 [6.625,13.325,2.055]、[6.775,13.475,2.055]，路径 6 点/0.41 m/净空 0.19 m；COMPLETED、READY_HOVER；1e3cb5bc078e4ee5b277dec5d4bf11e5，653.116 s、63,910,833 bytes、0 dropped |
| Zone A 退避修复后回归 | sess-1-78c44e06（探索交接） / sess-4-58199396（全流程） | `COVERAGE_TARGET_REACHED` 91.67%；PROBING→READY 16.74 s（0.391 m）及 12.22 s（0.387 m）；`gcs2_1f6e4a51dfee4a5292b4c4e1636b74bd` `PT1`/`PT2` `ARRIVED`、`COMPLETED`、返航；日志 `538170a4`（2,595,370 B）SHA PASS |
| Zone C 切换回归 | sess-5-2a066028 / gcs2_6b93f80f0682404dbfafa44546d0ab41 | 由 Zone A `SWITCH→READY`；`T2`/`T1` 均 `COMPLETED`、返航；日志 `c8e092a9`（3,353,350 B）SHA PASS |
| AWS 仓储切换回归 | sess-6-55ca3d54 | 由 Zone C `SWITCH→READY`（7/7 数据源、4/4 服务），`STOP→IDLE`；日志 `1e5a5ef0`（339,490 B）SHA PASS |
| AWS 仓储复验 | sess-1-acb6ac54 / gcs2_6a3ec145c5864e2d99e3a3611139448d | 2D 90.02%，交接净空 0.211585 m；[1.575,-5.775,2]、[2.025,-5.325,2] 均 ARRIVED、返航；0a8ff43e6f964a39b0887ba3f28edc69，74.195 s、7,387,489 bytes、0 dropped |
| AWS 仓储连续演示 | sess-1-ca21b8c3 / gcs2_133942b3c2324ede9027c8ba7589af7f | 2D 93.64%，READY，净空 0.268529 m；起点 [-3.678025,-1.965313,2.030104]，两航点 [-3.975,-1.725,2]、[-3.375,-1.725,2]，均 ARRIVED；COMPLETED、READY_HOVER；62f9e0933c2e403c84f3be47bb4497d9，33.789 s、3,280,892 bytes、0 dropped |

Zone A 复验地图版本：336ab65db67dd04ecd76af298846e5f5bbcc503e7c62804ed6bc1d0ea83df93a:714f98e9240b9635。仓储连续演示地图版本：c7fd5fd2b5ea92e19a65551810e2a5b01d002f111d86ef48cbf2d2a51eb8d028:9622d8d805d668b0。最后一次日志 SHA-256：4a762e92b776456cfa794e91d970689095df8472b40b33308ef0d5d0546b3899。

- Zone C：inspection_start.png、inspection_terminal.png、mission_samples.jsonl。
- Zone A：exploration_samples.jsonl、octomap_probe.txt、explore_terminal.png、zone_a_retry_samples.jsonl、zone_a_plan_fixed.log/png、zone_a_mission_samples.jsonl、zone_a_mission.log。
- AWS 仓储：retry_warehouse_mission.jsonl、full_workflow_resume.log、complete_workflow.log、complete_warehouse_explore.jsonl、complete_warehouse_mission.jsonl。
- 完整真实浏览器操作录像：gcs21_complete_browser_workflow.mp4，77.167 s、1,468,788 bytes，连续 155 张浏览器画面约 2 Hz 采样，按真实时间戳编码为 12 fps（间隔重复帧），无剪辑。覆盖待机启动、监控、探索、交接、规划、执行、档案、停止、历史分析及校验；0 JS exceptions。逐帧时间戳见 complete_browser_recording/timestamps.jsonl。
- 工作区截图：complete_warehouse_flight.png、complete_warehouse_explore.png、complete_warehouse_plan.png、complete_warehouse_mission.png、complete_warehouse_archive.png、complete_warehouse_stopped.png、complete_warehouse_analysis.png、complete_warehouse_verify.png、diagnostic_events.png。

保留首次完整录屏因按钮未就绪而失败的 full_workflow.log。早期仓储任务虽返回 COMPLETED，但自动化选择器并未正确填写不同目标，不作为覆盖不同空间位置的运动证据；后续两次有效任务已重新执行。

## 真实 PX4 日志

来源为只读 Underlay 历史 PX4 v1.14.3 SITL 记录 PX4-Autopilot/build/px4_sitl_default/log/2026-12-02/01_40_30.ulg。归档 ID 5a403707378a49a884bc77c2ee567603，58.012 s、539 数值字段、11,960,722 bytes，SHA-256 48f874108b66c0ef7535a3edea14e5d14dd19afd05bba4a1941d33bac0a421a2。浏览器实际选择位置与位置期望，因日志无有效时间配对而正确显示 RMSE N/A；姿态实际值与期望 Roll 在 0.05 s 容差下可配对 11,965 点，RMSE 0.016573 rad（CLI 核实）。证据 final_analysis_browser.log、ulog_rmse.png、m062_cli.json。

## 使用与边界

按照 [GCS 使用说明](../gcs/README.md) 安装固定版本日志解析依赖并启动。既有 start.sh 默认启动 Gazebo 与 RViz2；本轮实际完整浏览器流程使用 headless，GUI 联合运行 NOT RUN。Flight Log API 只读解析已归档数据，导入写档案；历史回放不触发运动控制。GT 仅用于独立评价或可视化。默认 enable_real_control=false，保留原业务控制路径和安全门禁。

## 自动化

已在隔离 Git worktree `/tmp/skysentinel-rc-verify`（detached `HEAD` `9622282`）上完成干净检出验证（不包含工作区未提交修改及历史 build/install 产物）：

- **Overlay 构建**：`./scripts/build.sh` 10 个软件包全部完成（12.8 s；仅 `sky_sentinel_gt_plugin` 存在既有 CMake `FindPkgConfig` warning）。
- **L0**：PASS（Python `compileall`、`check_engineering_consistency.py`、Shell `bash -n`）。
- **L1**：PASS（34 个测试文件，200 passed）。
- **L2**：PASS（43 passed，12.67 s）。
- **L3**：PASS（`zone_c_inspection`，7 s；经 Resident Gateway `POST /api/runtime/control` 启动与受控停止，`runtime_state=READY`、`gateway_ok=true`、`required_sources=7/7`、`required_services=5/5`、`/api/flight-logs` HTTP 200、`STOP → IDLE`、0 孤儿进程残留）。

## 后续阶段待办（非本次 RC 封板强制条件）

- 从原始 rosbag 和同步 GT/LIO 数据验证跨源时间映射；完整 Mission 自动规划路径时序与历史照片/视频时间联动。
- 全新宿主机/容器复现、独立断流/暂停/恢复/取消故障回归、已授权的独立 L4 PX4 SITL 飞行（当前均为 `NOT RUN`）。
- 工作区保留用户原有两处未提交修改，待用户确认后再决定是否单独提交：`route_planner_node.py`（`handover_deadline` `18.0 -> 35.0` s）与 `app.js`（`renderInspectSidebar()` 交接失败详情提示）。
