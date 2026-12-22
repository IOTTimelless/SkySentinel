# GCS-3-R2 最终验证

日期：2026-12-22。模式：KINEMATIC。设备：仿真 Zone C T1/T2。真实飞控：未连接。

## 结果矩阵

| 验收项 | 结果 | 证据与边界 |
|---|---|---|
| 空间几何一致性 | PASS | 使用 tunnel.bt 后 T1/T2 规划通过，净空分别为 0.4166 m、0.7847 m |
| T1/T2 观测位姿 | PASS | 观测位姿来自 Zone C manifest，实际到达并进入 CAPTURING/PERCEIVING |
| T1/T2 真实识别 | PASS | 三轮均 DETECTED/NORMAL，置信度约 0.946，原始/标注图像已保存 |
| 三轮自动 T2→T1 | PASS | gcs2_8ff3fdc0ffba47fca70c9ae4473d86ca、gcs2_26d12ff44f034c88b3a5083aba5179df、gcs2_58764b5790ed413ca77a02597cae232a 均完成并返回 home |
| SQLite 关联 | PASS | 最新三轮 mission、inspection、media 的 mission_id 一致，见 apps/logs/gcs3_archive/archive.sqlite3 |
| Gateway 重启恢复 | PASS | 重启 Gateway 后 /api/archive/missions 恢复最新任务列表和历史状态 |
| RGB 120 秒静止采样 | PARTIAL PASS | logs/gcs3_r2_browser/rgb_static_120s.csv，120/120 有效，1 次 age 超过 1 s，最大 age 1.252 s，序列增量 590，约 4.96 fps |
| RGB 运动/录像/自动巡检专项采样 | NOT RUN | 本轮未完成四类完整 120 秒协议，不能宣称稳定性最终通过 |
| 浏览器实时验收 | BLOCKED | logs/gcs3_r2_browser/gcs_desktop.png 证明页面可打开和三工作区布局存在，但 /events 长连接未稳定建立，页面显示 OFFLINE/N/A |
| 异常识别与人工复核 | NOT RUN | 本轮仅验证真实正常 T1/T2，未构造可观察异常样本 |
| GCS-2 核心回归 | PARTIAL | GCS 测试 5/5、Overlay 构建 3 packages PASS，完整 Mode A、暂停/恢复/取消组合回归未在本轮重跑 |
| PX4 SITL/真实飞行 | OUT OF SCOPE | 安全边界禁止启动、解锁和控制真实飞控 |

## 三轮任务摘要

每轮均使用 home [15.0,18.5,2.055,0.0]、地图 config/maps/zone_c/tunnel.bt 和清单 gcs2_zone_c_mission.yaml。T2 观测位姿为 [15.5,20.0,2.305,1.5707963267948966]，T1 为 [14.9,22.22,2.1,2.8788452629871832]。每轮 T2、T1 都经历 NAVIGATING → ARRIVED → ALIGNING → CAPTURING → PERCEIVING → EVALUATING → COMPLETED，返回 home 为 arrived_verified。

## 构建与测试

- colcon build --symlink-install --packages-select sky_sentinel_msgs sky_sentinel_perception sky_sentinel_mission：3 包通过。
- python3 -m unittest discover -s apps/ground_station/tests -v：5/5 通过。
- Python py_compile 与 Node --check：通过。
- 宿主没有 pytest 可执行文件，因此没有把 pytest 作为本轮结果声称。

## 最终状态

**GCS-3-R2：BLOCKED。** 核心空间几何、观测位姿、三轮 KINEMATIC 自动任务和档案恢复已经通过。浏览器实时事件链路、RGB 运动/录像专项稳定性以及异常/人工复核协议仍未完成，不能关闭 GCS-3，也不能进入 GCS-4。
