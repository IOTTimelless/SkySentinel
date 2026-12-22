# SkySentinel V1.0 仓库清理报告

## 当前结论

本轮完成了资产审计和低风险工程治理。没有根据文件名批量删除历史脚本、地图、模型或验收报告。Git 跟踪区未发现 build、install、log、Python 缓存或 SQLite WAL/SHM 等生成物。当前工作树约 1.4G，Git 跟踪文件约 118M，Git 对象库约 116.69MiB。工作树大体积来自本地构建、安装、日志和已忽略运行数据，这些文件未进入提交范围。

## 审计统计

| 项目 | 基线 |
| --- | ---: |
| Git 跟踪文件 | 804 |
| Markdown/PDF 文档 | 111 |
| scripts 跟踪文件 | 77 |
| 图片、录像、点云等媒体 | 69 |
| Git 跟踪文件体积 | 约 118M |
| 工作树体积 | 约 1.4G |
| Git 对象库 | 116.69MiB |

## 已完成治理

- 增加 config/runtime/zone_a_exploration.json 和 config/runtime/zone_c_inspection.json，明确场景、地图、任务清单、ROS Domain、Gazebo URI 与 Gateway 端口的绑定。
- 增加 scripts/skysentinel.sh 与 scripts/skysentinel_runtime.py，提供 profile preflight/start/status/stop、实例清单、Gateway 数据源 readiness 和只停止自身进程组的入口。
- 保留 scripts/gcs2_kinematic_start.py 作为底层已验证编排器，未删除历史 GCS2/GCS3 代理和实验脚本。现有文档及引用表明它们仍有复现价值。
- 完善 .gitignore，覆盖统一入口运行状态、PID/锁文件及本地 GCS 运行目录。
- 更新 AGENTS.md，加入构建缓存、运行产物、临时脚本、文档和提交暂存治理规则。
- 新增统一架构、部署和 Ground Station REST/SSE 接口文档，修复文档导航中的失效链接。

## 删除、合并与归档

本轮没有删除正式 Git 文件，没有移动历史验收报告，没有合并会丢失独有证据的过程文档。原因是阶段脚本、docs/validation/m2/tunnel.bt、GCS 代理和历史失败记录仍被当前启动说明或验收材料引用。可重新生成的 Python 缓存和 pytest 缓存已从工作树移除，未影响 Git 历史。

## 暂缓处理

- scripts/m05 至 scripts/phase2 阶段脚本：需要逐个验证复现命令和历史证据依赖。
- docs/validation/ 多份阶段报告：内容存在交叉，但仍保存唯一失败参数和验收边界，暂不合并删除。
- apps/ground_station/prototype/：作为冻结视觉参考保留，正式 frontend 不依赖其运行状态。
- apps/logs/gcs3_archive/ 与 logs/：当前由 .gitignore 隔离，未进行不可逆删除。

## 验证状态

- Python 编译检查：PASS。
- Shell 语法检查：PASS。
- 工程一致性检查：PASS，补齐 Ground Station 接口文档后相对链接有效。
- Git diff 检查：PASS。
- Overlay 构建：本轮未重新执行，标记 NOT RUN。
- 统一入口容器内真实启动：NOT RUN。宿主路径存在 Underlay，但默认容器路径 /workspace/mid360-uav-sim 只能在容器内确认。
- PX4、ARM、Offboard 和真实飞行：BLOCKED/OUT OF SCOPE。

## 限制

普通工作树体积不会因本轮提交自动下降，因为本地 drone_ws/build/install、历史 logs 和运行媒体仍由用户环境保留。Git 提交只减少未来工作树污染，不能自动压缩历史 Git 对象库。本轮没有使用 Git filter-repo、强制推送或删除用户运行数据。

## V1.0 清理执行记录

根据本报告执行了低风险清理。已删除可重新生成的 `*.pyc`、`__pycache__/`、`.pytest_cache/`、根目录 `log/` 和 `drone_ws/log/`。保留 `drone_ws/build/` 与 `drone_ws/install/`，因为当前容器运行和后续构建可能复用它们。保留 `logs/` 与 `apps/logs/`，其中包含历史运行、巡检媒体、数据库和验收证据。

清理后工作区约 `1.2G`，其中 `logs/` 约 `1.2G`，`apps/logs/` 约 `12M`，`drone_ws/build/` 约 `21M`，`drone_ws/install/` 约 `4.7M`。Git 状态未改变现有正式文件，未删除正式 Git 跟踪文件。
