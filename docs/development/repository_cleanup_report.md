# SkySentinel V1.0 仓库清理报告

## 当前结论

本轮完成了对当前 main 工作树的实际精简。删除了 9 个已被正式 ROS 包或当前测试替代的阶段脚本，删除了 4 份被当前验收和架构文档覆盖的过程文档，并将 Zone C 正式地图迁移到语义明确的配置资产目录。未修改 Git 历史、Underlay 或用户运行数据。

## 同口径前后统计

| 项目 | 清理前 HEAD | 清理后工作树目标 | 变化 |
| --- | ---: | ---: | ---: |
| Git 跟踪文件 | 819 | 806 | -13 |
| Markdown/PDF | 122 | 118 | -4 |
| scripts/ 跟踪文件 | 79 | 70 | -9 |
| 图片、录像、点云等媒体 | 76 | 76 | 0 |
| Git 跟踪资产体积 | 约 118 MB | 待本地提交后复核 | 主要减少 9 个旧脚本和 4 份文档 |

清理后统计按 git ls-files 计算。地图迁移保持文件数量不变。当前工作区还存在用户已有修改和一个未跟踪的稳定性证据文件，这些内容未被清理流程删除。

## 实际删除与迁移

删除的脚本如下，均已检查当前源码、测试和启动入口，没有被现行链路调用：

- scripts/m061r1/analyze_static.py
- scripts/m061r1/collect_gt.py
- scripts/m061r1/plot_geometry.py
- scripts/m061r2/analyze_static_r2.py
- scripts/m061r2/collect_static_r2.py
- scripts/m2r1/forces.py
- scripts/m2r1/recovery.py
- scripts/m3/view.py
- scripts/phase2/verify_sitl_motion.py

保留仍被测试直接导入或作为现行入口依赖的兼容工具，例如 m05_world_math.py、m2/navigation.py、m3/monitor.py 和 gcs2_kinematic_start.py。gcs2_loopback.py 仍由 gcs3_local_proxy.py 调用，因此没有删除。

Zone C 地图从 docs/validation/m2/tunnel.bt 迁移到 config/maps/zone_c/tunnel.bt。迁移前后 SHA-256 均为 6790d24c80cce1a71b704377071e6138f8f9b7e6c4f709150ff8298f3f53435c。运行配置、地面站说明、M2 回归测试和 M2-R1 工具已改用新路径。历史证据日志中的旧绝对路径按原始记录保留。

删除的文档如下：

- docs/validation/GCS-3_R1_requirement_matrix.md
- docs/validation/GCS-3_R1_final_validation.md
- docs/validation/GCS-3_capability_audit.md
- docs/validation/engineering_consolidation_report.md

R1 的需求和运行边界已在 GCS-3_acceptance_report.md、GCS-3_R2_root_cause_analysis.md、GCS-3_R2_final_validation.md 及当前架构文档中保留。README 和文档索引已改指向本报告。

## 验证状态

- git diff --check：PASS。
- 当前路径引用扫描：PASS，正式源码、配置和测试不再引用旧地图路径。历史 evidence JSONL 中保留旧路径作为当时运行记录。
- Python 语法检查、ROS 2 Overlay 构建、正式 KINEMATIC 启动和任务回归：本轮尚未重新执行，标记 NOT RUN。
- PX4、ARM、Offboard 和真实飞行：BLOCKED/OUT OF SCOPE。

## 工作区保护

本轮没有执行 git reset --hard、git clean -fd、强制 Push 或历史重写。Underlay 未修改。用户已有的 GCS-4_acceptance_report.md、运行配置、文档审计、scripts/skysentinel_runtime.py 修改和未跟踪稳定性证据文件继续保留。

## Git 差异

本轮应使用以下命令复核真实变更：

    git diff --stat
    git diff --name-status
    git ls-files | wc -l
    git ls-files '*.md' '*.pdf' | wc -l
    git ls-files 'scripts/**' | wc -l

本地提交前仍需执行受影响测试、工程一致性检查、文档链接检查和 Overlay 构建。只有这些检查完成后，才能将本轮清理提交标记为已验证。
