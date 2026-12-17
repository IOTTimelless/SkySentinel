# SkySentinel M6 — 完整系统集成与最终验收报告

> 严格区分 **PASS**、**BLOCKED**、**NOT RUN** 与 **STATIC VERIFIED**，如实披露所有实测结果与未完成边界。

---

## 1. 全量验收矩阵

| 验收域 | 状态 | 实测证据与说明 |
|---|---|---|
| **10 包独立干净检出构建** | **PASS** | `/tmp/skysentinel_m6_clean_verify` 全新检出 `./scripts/build.sh` **10/10 包 13.0 s 编译通过**，`ros2 pkg list` 全部发现 |
| **M0–M6 全量自动化回归测试** | **PASS** | 13 个测试套 **124 / 124 PASS**（`assets`: 4, `m061r1`: 14, `m061r2`: 18, `m062`: 27, `m063`: 5, `m1`: 12, `m2`: 2, `m2r1`: 2, `m3`: 11, `m4`: 5, `m5`: 3, `phase1`: 7, `sky_sentinel_world/test`: 14）+ `check_camera_fov.py` 12/12 |
| **机器人描述与独立工业模型库（Stage A）** | **PASS** | `sky_sentinel_description`（URDF/Xacro + `robot_state_publisher`）与 `sky_sentinel_world/models/`（6 个独立工业模型 + 独立 `.material`）落地，原 `.world` 与几何回归零变化 |
| **M4 工业设备视觉感知与异常识别** | **PASS** | 真实 Gazebo Classic 11 两轮 66 个在线多视角样本 + 24 个退化样本实测：检测 Macro F1 = **1.0000**、异常 Macro F1 = **1.0000**、UNKNOWN = **1.0000**、质量拒识 = **1.0000**、均值耗时 **26.09 ms**（P95 **34.87 ms**），零 GT 推理依赖 |
| **M5 多设备自主巡检与结构化报告** | **PASS** | 真实 Gazebo 7 目标连续巡检 + 自主返航（62.80 s，`returned_home=true`）：T1–T6 全部准确识别（3 正常 / 3 异常），T3 偏航自动对准校正，T7 空墙有限重试后标记 `PERCEPTION_FAILED`，JSON/MD/HTML 报告归档至 `docs/validation/m5/` |
| **M3 探索→地图交接→导航→动态障碍绕行闭环** | **PASS（历史 Phase 1 复验）** | Phase 1 复验 `phase1_m3_reverify` 退出码 0（A 区探索 96.11%、A1/A2/A3 全达、双动态障碍绕行，9 项审计 8/9 True，`hold` 首次撤销 0.010 m 漂移已如实记录） |
| **M5/M6 完整巡检演示（预建管廊航路模式）** | **PASS（明确标记预建地图/航路模式）** | 通过 `scripts/run_skysentinel_mission.py` 一键启动统一 ROS 2 栈完成 7 目标连续巡检与返航；**本轮 M5/M6 连续巡检采用预建管廊通道航路（不宣称本轮单次运行中重新执行了全廊自主探索）** |
| **RViz2 配置文件与视觉配置** | **STATIC VERIFIED** | `skysentinel_full_mission.rviz` 已配置并通过包安装；容器无头环境未启动 GUI 录屏 |
| **连续不剪辑 RViz2 GUI 录像** | **NOT RUN** | 当前容器无桌面 GUI 显示器/录屏环境，保留全部原始/标注图像与结构化任务日志 |
| **Phase 2 真实 PX4 SITL 飞行导航与失效保护闭环** | **BLOCKED** | M0.6.3 飞行中失效保护尚未闭环，本阶段严格遵守安全约束保持 `enable_real_control=false`，未启用真实 PX4 解锁/起飞/Offboard 飞行 |

## 2. 本轮完整 Git 提交历史（本地 `main`，未 Push）

- `6cb161c` `feat(assets): add sky_sentinel_description and standalone industrial model library`
- `43402d0` `feat(perception): add sky_sentinel_msgs and sky_sentinel_perception package`
- `58b76b8` `feat(perception): calibrate Gazebo CV detectors and complete M4 evaluation`
- `6e14189` `feat(mission): implement M5 multi-device inspection scheduler, lifecycle executor, node, and reports`
- `feb3bd6` `feat(mission): add unified full-system launch, RViz config, and M5 Gazebo inspection verification`
- 本次提交：`docs(m6): publish M6 system architecture and final acceptance report`

## 3. 干净检出复现命令

```bash
# 容器内独立干净检出构建
git clone --no-hardlinks /workspace/SkySentinel /tmp/skysentinel_verify
cd /tmp/skysentinel_verify
./scripts/build.sh
source ./scripts/env.sh
ros2 pkg list | grep '^sky_sentinel_'

# 一键运行完整 7 目标工业巡检演示（无头 Gazebo + 完整 ROS 2 栈）
python3 /workspace/SkySentinel/scripts/run_skysentinel_mission.py --output-dir /workspace/SkySentinel/logs/m6_demo --domain-id 68
```

## 4. 遗留风险与后续建议

1. **真实 PX4 动态飞行闭环（Phase 2 / M0.6.3）**：需在专项安全授权下单独解决 PX4 飞行中失效保护验证，再将 `sky_sentinel_mission` 的运动后端从 `kinematic_driver_node` 切换至 `sky_sentinel_motion` SITL 控制器。
2. **RViz2 GUI 演示录屏**：在具备 X11/桌面显示的宿主机或转发显示环境中运行 `rviz2 -d $(ros2 pkg prefix sky_sentinel_mission)/share/sky_sentinel_mission/rviz/skysentinel_full_mission.rviz` 并同步启动 `run_skysentinel_mission.py` 即可录制完整演示视频。
3. **模型资产 Stage B/C**：按 `SkySentinel_model_asset_architecture.md` 逐步将 `m04_*` 障碍物抽离为 `<include>` 模型库并按需引入精细 `.dae` 视觉 Mesh。
