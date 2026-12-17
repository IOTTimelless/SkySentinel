# `sky_sentinel_world`

## 1. 模块职责

`sky_sentinel_world` 管理 SkySentinel 的科幻工业管廊 Gazebo Classic 世界文件、6 类独立可复用工业设备模型库（正常/异常双态）、材质资源、巡检目标配置及程序化场景/障碍生成工具。

## 2. 在系统中的位置

独立仿真场景资产包，通过 `env-hooks` 注册 `GAZEBO_MODEL_PATH` 与材质路径，供 Gazebo 仿真与离线测试复用。

## 3. 内部目录结构

```text
sky_sentinel_world/
├── config/
│   ├── inspection_targets.yaml         # 巡检目标清单（位置、类型、观察基准）
│   └── anomaly_ground_truth.yaml       # 仿真异常真值（仅离线评估使用，严禁接入感知推理）
├── env-hooks/                          # GAZEBO_MODEL_PATH 环境变量钩子
├── materials/scripts/                  # 工业管廊材质定义
├── models/                             # 6 类独立 SDF 模型目录（electrical_cabinet / industrial_valve / pressure_gauge 各正常+异常）
├── scripts/                            # 场景资产、模型导出、设备状态切换与动态障碍生成工具
├── test/                               # 场景布局、相机视野、资产与设备状态测试
└── worlds/                             # sky_sentinel_utility_tunnel_world.world
```

## 4. 对外接口

- **World**：`worlds/sky_sentinel_utility_tunnel_world.world`
- **Models**：`electrical_cabinet_{normal,alarm}`、`industrial_valve_{normal,leak}`、`pressure_gauge_{normal,high}`

## 5. 依赖关系

- 独立资产包，不依赖任何上层业务包。

## 6. 独立构建与测试

```bash
colcon build --packages-select sky_sentinel_world
python3 -m pytest -q tests/assets/test_model_assets.py
```
