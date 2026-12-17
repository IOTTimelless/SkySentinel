# 当前状态与技术债务

更新时间：2026-12-17（以当前 checkout 为准）

## 已确认

- 10 个正式 ROS 2 package 位于 `drone_ws/src`。
- Mission、Navigation、Motion 已有 typed service 合同；正式 Mission 路径执行只走 Motion 服务。
- KINEMATIC、OBSERVE_ONLY 和门控 SITL_CONTROL 入口已存在。
- Gazebo 世界、机器人描述、工业设备模型、感知和历史验收材料均保留。
- Underlay 仍是外部运行前提，当前仓库未声明可在全新系统独立构建。

## 未重新验证

- 本次治理后的 `colcon build`、ROS 2 启动、完整 Gazebo 和 PX4 SITL 回归（`NOT RUN`：当前环境没有可用 pytest/ROS 运行时证据）。
- GCS 独立应用的当前实现与验收状态（`NOT RUN`：仓库未发现正式 `apps/ground_station`）。

## 技术债务

1. 仍有历史阶段脚本和旧接口适配器，需要继续按复现价值分类。
2. 部分包和历史报告仍记录容器内绝对路径；运行入口已支持环境变量覆盖，存量引用需逐步收敛。
3. Underlay 版本、补丁和构建选项需要补齐可机器读取的锁定文件。
4. SITL 安全门禁和失败保护仍须在目标环境重跑，不能用单元测试替代。
5. 根项目许可证尚未在本轮擅自选择；第三方许可证清单继续维护。
