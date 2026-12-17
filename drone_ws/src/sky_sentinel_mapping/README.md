# `sky_sentinel_mapping`

## 1. 模块职责

`sky_sentinel_mapping` 负责 SkySentinel 的空间参考系、三态三维地图与版本化地图交接，包括：

- 一次性 `world → camera_init` 静态锚定（`WorldAnchor` / `OneShotWorldAnchorGuard`）；
- ENU/NED、FLU/FRD、SE(3) 坐标变换与同参考点断言；
- 仿真时间戳审计与严格插值对齐；
- 三态体素地图（`CELL_UNKNOWN=0`、`CELL_FREE=1`、`CELL_OCCUPIED=2`）、3D EDT 净空计算与六层高度投影；
- OctoMap `.bt` 版本化快照（SHA-256 校验）与 C++ `read_tree` 读取器。

## 2. 在系统中的位置

`sky_sentinel_mapping` 位于基础数学与地图层，为 `sky_sentinel_exploration`、`sky_sentinel_navigation`、`sky_sentinel_motion` 提供统一的坐标变换与三态地图抽象。

## 3. 内部目录结构

```text
sky_sentinel_mapping/
├── config/                    # mapping_default.yaml
├── launch/                    # mapping.launch.py
├── scripts/                   # world_anchor_node, map_snapshot_node 可执行入口
├── src/                       # read_tree.cpp (C++ OctoMap OcTree 读取器)
└── sky_sentinel_mapping/
    ├── core/                  # 零 ROS 节点依赖：transforms.py, time_align.py, geometry.py, world_math.py, volume.py, snapshot.py
    └── ros_interface/         # ROS 2 节点：world_anchor_node.py, map_snapshot_node.py
```

## 4. 核心业务流程与不变量

- `UNKNOWN` 永远不会被降级为 `FREE`，规划和净空检查一律将未知体素视为不可通行。
- `world → camera_init` 仅在静止初始化阶段建立一次固定变换，禁止运行时动态修正定位误差。

## 5. 对外接口

- **Executables**：`world_anchor_node`、`map_snapshot_node`、`read_tree`
- **Service**：`/sky_sentinel/mapping/save_snapshot`（`std_srvs/srv/Trigger`）
- **TF**：发布静态 `world → camera_init`

## 6. 依赖关系

- 仅依赖标准 ROS 2 消息（`nav_msgs`、`geometry_msgs`、`octomap_msgs`、`tf2_ros`）、`octomap` C++ 库及 `numpy`/`scipy`。

## 7. 独立构建、启动与测试

```bash
colcon build --packages-select sky_sentinel_mapping
ros2 launch sky_sentinel_mapping mapping.launch.py
python3 -m pytest -q tests/phase1/test_mapping_package.py tests/m061r2/test_transforms.py tests/m061r2/test_time_align.py
```
