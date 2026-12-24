# GCS 3.0 飞行日志重建阶段记录

日期：2026-12-24

## 目标

撤销此前叠加在 GCS 上的飞行日志实现，重新按 GCS 3.0 要求建立 PX4 原生 ULog 链路。当前源码不再使用自定义 JSONL 作为飞行日志主格式，也不把 ROS 业务数据伪装成 PX4 飞控数据。

## 已交付

- 移除上一版 px4_ulog.py、旧分析页面、旧 ULog API、旧 ULog 测试和旧 SQLite ULog 表。
- 新增 apps/ground_station/gateway/flightlog/，分为原生 ULog 只读存储、SQLite 索引和应用服务。
- 原始 PX4 .ulg 文件保持不变，只在 PX4 Logger 根目录下发现和读取。
- 只接受真实 ULog 文件头，区分 COMPLETE、INCOMPLETE、INVALID 和 REJECTED。
- 解析起止时间、持续时长、真实 dataset/multi_id/field、SHA-256 和真实字段序列。
- 新 Gateway 接口为 /api/flight-logs、/api/flight-logs/<path>、/series 和 /download。
- SQLite 只保存发现索引及 session_id、mission_id、plan_id、场景和模式关联。
- 新增前端“飞行日志”工作区，提供日志档案、真实字段选择、曲线、统计信息和原始文件下载。

## 验证证据

- 容器测试：23 passed。
- 前端 JavaScript 语法检查通过。
- Python 编译检查通过。
- 容器内真实 PX4 Logger 目录扫描到 27 个 COMPLETE 和 1 个 REJECTED 原生 ULog。
- 示例日志 2026-12-05/11_57_29.ulg 解析出 3.024 s 和 1715 个真实字段。

## 当前未完成

- 本轮尚未产生新的 PX4 SITL 运行日志。隔离启动被现有仿真实例安全互斥拦截，原脚本报告已有 gzserver/gzclient，因此没有停止或干扰已有实例。
- 尚未完成本轮 PX4 SITL A-H 全阶段验收、PlotJuggler 验证、本地 PX4 Flight Review 验证和真实浏览器截图。
- 当前页面已具备新数据入口和基础曲线，专业分析工作台的多图联动、事件标记、量化评价和第三方工具联动仍待独占 SITL 证据后继续实现。

当前状态：INCOMPLETE。历史样本解析通过不能替代本轮新的 PX4 SITL 运行证据。
