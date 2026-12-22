# GCS-3-R2 根因分析

日期：2026-12-22。运行后端：KINEMATIC。基线为 5335158。

## 结论

R1 的 endpoint outside safe volume 由地图快照与任务场景不一致引起。R1 使用 docs/validation/m3/r18/snapshot.bt，该快照属于 M3 A 区探索，不能覆盖 Zone C 的 T1/T2 观测区域。GCS-2 已成功使用 docs/validation/m2/tunnel.bt。在同一 Zone C 清单和启动位姿下切换到 tunnel.bt 后，Navigation 通过安全包络检查并返回有效路径，没有证据表明规划器或碰撞半径需要放宽。

## 对比基线

| 项目 | R1 | GCS-2/R2 |
|---|---|---|
| 地图 | M3 A 区 snapshot.bt | M2 tunnel.bt |
| 任务清单 | 默认/历史配置 | drone_ws/src/sky_sentinel_mission/config/gcs2_zone_c_mission.yaml |
| Home | Zone C 任务启动点之外 | [15.0, 18.5, 2.055, 0.0] |
| 坐标 | Navigation 使用 camera_init | camera_init = world - [4.0, 14.0, 0.055] |
| 结果 | 起点和终点越界或负净空 | T2 0.7847 m，T1 0.4166 m 规划净空 |

tunnel.bt 的离线安全净空为 home 1.1332 m、T2 观测位姿 0.9365 m、T1 观测位姿 1.0109 m。R1 快照对这些 Zone C 点给出约 -0.454 m，与拒绝日志一致。

## 修复

scripts/gcs2_kinematic_start.py 新增 --mission-config，让启动器将同一份 Zone C manifest 同时传给正式 Mission 和 Gateway。启动文档明确 A 区 snapshot.bt 与 Zone C tunnel.bt 的适用边界。没有关闭安全包络、修改碰撞半径、强制接受非法终点或绕过 Navigation。

## 运行证据

- R2 三轮任务日志：logs/gcs3_r2_auto1/、logs/gcs3_r2_auto2/
- 三轮报告：logs/gcs3_r2_auto1/mission/、logs/gcs3_r2_auto2/mission/
- 正式地图：docs/validation/m2/tunnel.bt
- 正式清单：drone_ws/src/sky_sentinel_mission/config/gcs2_zone_c_mission.yaml

## 剩余问题

宿主浏览器通过 socat → docker exec 回环访问时，REST 请求可用，但前端 /events 长连接无法稳定保持，导致页面显示 OFFLINE/N/A。这属于部署传输链路问题，不能用截图或 REST 成功替代浏览器实时验收。
