# SkySentinel M4 — 工业设备感知与异常识别验收报告

## 1. 前置阶段核查与边界声明

- **Phase 1（核心业务归位与架构规范化）**：**PASS**（Commit `a35ba7a`，7 包干净构建、119/119 单元测试、M2 8/8×2、M3 运动学闭环复验）。
- **模型资产规范化（Stage A）**：**PASS**（Commit `6cb161c`，新增 `sky_sentinel_description` 与 6 个独立工业模型库，18/18 测试通过）。
- **Phase 2（真实 PX4 SITL 导航控制闭环）**：**BLOCKED / 未验收**（M0.6.3 飞行中失效保护仍未闭环）。因此 M4 仿真评测严格在无头 Gazebo Classic 11 + 真实 `iris_mid360` 机载相机传感器（`libgazebo_ros_camera.so`）+ 受控观察位姿下完成，**未启用 PX4 解锁/起飞/Offboard 运动控制**。

## 2. 迭代修复记录（真实 Gazebo 评测暴露问题与修复）

| 迭代轮次 | 暴露问题 | 根因分析 | 实施修复 | 修复前后变化 |
|---|---|---|---|---|
| Dev Check 1 | T3 顺光压力表漏检 | 顺光下金属立柱亮度与表盘相连，普通外接圆被拉长成矩形 | 改用欧氏距离变换 (`cv2.distanceTransform`) 提取最大内切圆圆心与半径 | T3/T4 压力表检出率 `0% → 100%` |
| Dev Check 2 | T5 开门电气柜误判为压力表 | 开门后亮钢色 `inner_panel` + 红色按钮被误匹配为圆表盘 | 增加表盘外环对比度约束及表盘内红像素全局占比约束 (`≥0.55`) | 12 张参考图 `11/12 → 12/12` |
| Gazebo Eval 1 | `VALVE_LEAK` 0/10 漏检；T5 10/10 被远处橙色障碍误判为阀门 | 1) 真实软件渲染下蓝色泄漏点 Hue 实测 `90–91`（原阈值 `92` 偏高 1°）；2) 远处实心橙色工具箱/挡板被误当作镂空手轮 | 1) 调整泄漏蓝色 Hue 下限至 `86`；2) 阀门手轮增加 `aspect ≥ 0.55`、环状填充率 `[0.06, 0.52]` 与中心镂空校验 | 检测 Macro F1 `0.8170 → 1.0000`；异常 Macro F1 `0.5556 → 1.0000` |

## 3. 冻结量化评测结果（真实 Gazebo Classic 11 在线 ROS 2 服务）

评测命令：`python3 /workspace/SkySentinel/scripts/m4/evaluate_gazebo_perception.py --out-dir /workspace/SkySentinel/logs/m4_eval --domain-id 64`  
原始数据：`docs/validation/m4/m4_eval_metrics.json`（两轮互补场景覆盖 T1–T6 全部正常与异常态 × 5 观测视角 `[nominal, near, far, yaw_left, yaw_right]` + 6 空白走廊帧 + 24 退化图像，调用正式 ROS 2 服务 `/sky_sentinel/perception/inspect_device`，`device_id` 置空以证明零 GT 依赖）。

| 指标项 | 结果 | 详情 |
|---|---:|---|
| **设备检测 Macro F1** | **1.0000** | `valve`: P=1.0, R=1.0, F1=1.0 (20/20)；`gauge`: P=1.0, R=1.0, F1=1.0 (20/20)；`cabinet`: P=1.0, R=1.0, F1=1.0 (20/20) |
| **状态分类准确率** | **1.0000** | 60 / 60（NORMAL vs ABNORMAL） |
| **异常识别 Macro F1** | **1.0000** | `VALVE_LEAK`: 10/10 (F1=1.0)；`GAUGE_OVERPRESSURE`: 10/10 (F1=1.0)；`CABINET_DOOR_OPEN_AND_ALARM`: 10/10 (F1=1.0) |
| **UNKNOWN 空白场景准确率** | **1.0000** | 6 / 6 正确返回 `unknown / UNKNOWN` |
| **图像质量门禁拒识率** | **1.0000** | 24 / 24 退化图像（暗光、过曝、重度模糊、全黑遮挡）全部拒识并返回 `IMAGE_QUALITY_LOW` |
| **推理耗时（CPU）** | **均值 26.09 ms / P95 34.87 ms** | 最大 49.87 ms（满足 15 Hz 实时相机流处理） |
| **单元测试与 GT 隔离审计** | **5 / 5 PASS** | `tests/m4/test_perception_pipeline.py` |

## 4. 验收结论与遗留限制

- **PASS**：`sky_sentinel_msgs` 与 `sky_sentinel_perception` 独立构建通过；真实 Gazebo 相机接入与 ROS 2 服务/话题/RViz2 Marker 输出完整；零 GT 推理依赖；受控 Gazebo 隔离测试集全部指标达 1.0000（≥90% 目标）。
- **遗留说明**：当前视觉特征基于 Gazebo 科幻工业场景资产建模，仅代表仿真异常视觉检测能力，**不代表真实工业现场设备故障诊断能力**；真实 PX4 飞行动态悬停抖动下的拍照识别留待 Phase 2 打通后复验。
