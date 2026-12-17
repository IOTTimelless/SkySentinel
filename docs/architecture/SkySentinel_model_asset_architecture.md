# SkySentinel 机器人描述与工业模型资产架构审计与设计

> 审计基准：`SkySentinel` `main` 分支（Commit `a35ba7a`），Underlay `/workspace/mid360-uav-sim`（只读）。  
> 编写日期：2026-12-17

---

## 1. 现状全面审计

### 1.1 资产盘点（源码核实）

| 资产类型 | SkySentinel 现有数量 | 实际路径与组织方式 | Underlay 依赖与许可证 |
|---|---|---|---|
| **URDF / Xacro** | **0** | 缺失；RViz2 中无 `robot_description` 与静态传感器 TF 树（需靠手动 `static_transform_publisher` 零散补齐） | 无 |
| **无人机 SDF** | **0**（运行期临时派生） | `scripts/m0_5_start.py`、`scripts/m1_mode_a_start.py`、`scripts/m3/run.py` 等在 `/tmp` 或 `logs/` 下动态解析改写 Underlay SDF | `PX4-Autopilot/.../models/iris_mid360/iris_mid360.sdf`（745 行，**BSD-3-Clause**） |
| **无人机 Mesh** | **0** | 通过 `GAZEBO_MODEL_PATH` 间接引用 Underlay | `model://iris/meshes/{iris.stl, iris_prop_ccw.dae, iris_prop_cw.dae}`（BSD-3-Clause） |
| **Gazebo World** | **1**（15,086 行） | `drone_ws/src/sky_sentinel_world/worlds/sky_sentinel_utility_tunnel_world.world` | 无 |
| **独立工业模型库 (`model.config` + `model.sdf`)** | **0** | 全部工业设备（`inspection_T1..T6`）由 `scripts/generate_assets.py` 在运行期拼装 XML；全部 M0.4 障碍物（16 个 `m04_*`）由 `scripts/generate_navigation_obstacles.py` 直接写入 `.world` 文件末尾 | 无 |
| **独立材质脚本 (`.material`)** | **0** | 颜色以 `PALETTE` 字典硬编码在 `generate_assets.py` L6 中，每个 `<visual>` 重复内联 `<ambient>/<diffuse>/<emissive>` | 无 |

### 1.2 现有 Python 生成 SDF 方式的工程维护性评估

#### 优势（应保留）
1. **参数化布局与状态切换**：`config/inspection_targets.yaml` + `config/anomaly_ground_truth.yaml` 驱动 T1–T6 的坐标、朝向、指针角度、柜门开角与指示灯状态，适合批量实验与测试集自动采集。
2. **几何可验证性**：`test_layout.py`、`test_inspection_assets.py`、`test_device_states.py`、`test_navigation_obstacles.py`、`check_camera_fov.py` 能直接解析简单几何体（Box/Cylinder）做保守包围盒、视锥和 0.5 m / 0.6 m 净空验证。

#### 长期维护痛点（必须整改）
1. **单文件膨胀**：`sky_sentinel_utility_tunnel_world.world` 达到 **15,086 行**（地面、44 面墙体、地面标线 4,500 行、顶棚 1,800 行、16 个障碍物 1,587 行全部内联），任何局部修改都会产生大范围 Git diff，难以多人协作与复用。
2. **设备资产不可独立加载与复用**：阀门、压力表、电气柜不存在独立 `model://` 目录，无法在其他 World 中通过 `<include>` 复用，也无法用 `gazebo` / `spawn_entity.py` 单独加载调试。
3. **视觉、碰撞、材质耦合在 Python 逻辑中**：修改外观配色或更换复杂 Mesh 必须修改生成器函数代码，而非替换模型资源文件。
4. **缺少标准机器人描述（URDF/Xacro）**：
   - `iris_mid360` 的传感器安装外参（`base_link` → `ros_imu_link (0,0,0.02)` → `mid360_link (0,0,0.16)` → `camera_link (0.25,0,0,0,0.4,0)` → `camera_optical_frame`）只在 Underlay SDF 中存在；
   - RViz2 无法加载标准 `RobotModel` 展示无人机本体和传感器朝向；
   - 不同启动脚本重复复制“删 PX4 插件、改 static、补 IMU noise”的 XML 补丁逻辑。
5. **路径与环境风险**：`sky_sentinel_world/CMakeLists.txt` 未导出 `GAZEBO_MODEL_PATH`，`scripts/env.sh` 只导出 Underlay PX4 模型路径，尚未注册 SkySentinel 自有模型库路径。

---

## 2. 目标模型资产体系架构

```mermaid
flowchart TB
  subgraph DESC["sky_sentinel_description (ROS 2 机器人描述包)"]
    URDF["urdf/iris_mid360.urdf<br/>urdf/iris_mid360.urdf.xacro"]
    CFG_R["config/sensor_extrinsics.yaml"]
    LAUNCH_R["launch/robot_description.launch.py<br/>(robot_state_publisher)"]
    MESH_REF["复用 Underlay BSD-3-Clause Meshes<br/>(iris.stl / prop_cw / prop_ccw)"]
  end

  subgraph WORLD["sky_sentinel_world (场景与独立工业模型库)"]
    LIB["models/ (独立 Gazebo 模型库)"]
    V_N["industrial_valve_normal/<br/>model.config + model.sdf"]
    V_A["industrial_valve_leak/<br/>model.config + model.sdf"]
    G_N["pressure_gauge_normal/<br/>model.config + model.sdf"]
    G_A["pressure_gauge_high/<br/>model.config + model.sdf"]
    C_N["electrical_cabinet_normal/<br/>model.config + model.sdf"]
    C_A["electrical_cabinet_alarm/<br/>model.config + model.sdf"]
    MAT["materials/scripts/sky_sentinel_industrial.material"]
    GEN["scripts/generate_assets.py<br/>scripts/export_model_library.py<br/>(保留批量布局与场景组合)"]
    WFILE["worlds/sky_sentinel_utility_tunnel_world.world<br/>(主场景 + 组合式场景变体)"]
  end

  URDF --> LAUNCH_R
  MESH_REF -.只读引用.-> URDF
  LIB --> V_N & V_A & G_N & G_A & C_N & C_A
  MAT -.材质定义.-> LIB
  GEN --> LIB
  LIB -.model:// include.-> WFILE
```

### 2.1 设计原则（严格对齐补充要求）
1. **动静分离，不强行全转 URDF**：
   - **无人机本体与传感器**使用标准 **URDF / Xacro**（`sky_sentinel_description`），服务于 `robot_state_publisher`、TF2 静态外参树与 RViz2 `RobotModel` 显示；Gazebo 物理仿真仍复用 Underlay PX4 `iris_mid360.sdf`（避免重复建模与破坏 PX4 lockstep/电机动力学）。
   - **静态工业设备与障碍物**使用标准 **Gazebo SDF 模型库**（`model.config` + `model.sdf`），不强行转换为 URDF。
2. **独立工业模型库（`sky_sentinel_world/models/`）**：
   - 每类设备及其典型状态拥有独立目录，可被 `<include><uri>model://...</uri></include>` 或 `spawn_entity.py` 独立加载；
   - 视觉几何（`<visual>`）、简化碰撞几何（`<collision>`）和材质配置（`materials/scripts/sky_sentinel_industrial.material` + `config/palette.yaml`）分离管理；
   - 保留 `meshes/` 扩展槽位，未来引入 `.dae`/`.stl` 精细网格时无需改动碰撞盒或业务代码。
3. **World 职责收敛 + 保留程序化生成能力**：
   - 保留 `scripts/generate_assets.py`、`scripts/device_state.py`、`scripts/export_model_library.py` 用于批量生成独立模型库、根据 YAML 布局组合场景及切换设备状态；
   - 提供组合式场景导出能力（基于 `<include><uri>model://...</uri></include>`），同时在迁移过渡期保证原有 `sky_sentinel_utility_tunnel_world.world` 与 4 套几何回归测试 **100% 兼容、外观/碰撞/坐标零未经批准变更**。
4. **资源路径与许可证合规**：
   - `sky_sentinel_world` 通过 `ament_environment_hooks` / `scripts/env.sh` 统一注册 `GAZEBO_MODEL_PATH` 与 `GAZEBO_RESOURCE_PATH`，禁止硬编码宿主机个人路径；
   - 所有复用 Underlay `iris` Mesh 保留 BSD-3-Clause 来源声明与 `THIRD_PARTY_LICENSES.md` 说明；
   - 全部 URDF/Xacro/SDF/Material/YAML 纳入 Git 版本管理。

---

## 3. 分阶段零回归迁移方案

| 阶段 | 范围 | 验收与不变性门禁 |
|---|---|---|
| **Stage A（本期立即可执行）** | 新建 `sky_sentinel_description`（URDF/Xacro + `robot_state_publisher` Launch + 传感器外参表）；在 `sky_sentinel_world/models/` 导出 6 个标准工业设备模型库与独立 `.material` 材质文件，注册 `GAZEBO_MODEL_PATH`，补齐模型独立加载与 URDF 解析测试 | 1) `sky_sentinel_utility_tunnel_world.world` 字节级零破坏；2) `test_layout.py` / `test_inspection_assets.py` / `test_device_states.py` / `test_navigation_obstacles.py` / `check_camera_fov.py` 全通过；3) 所有独立 SDF 模型与 URDF 均通过解析与 Gazebo/ROS2 加载验证 |
| **Stage B（后续按需渐进）** | 将 `m04_*` 静态障碍物逐批抽离为 `sky_sentinel_world/models/m04_*` 并提供 `<include>` 组合版 `.world`；同步升级几何测试支持递归解析 `<include>` | 迁移前后碰撞包围盒坐标误差 = 0.0 m，M2 8/8 与 M3 净空测试结果完全一致 |
| **Stage C（视觉增强阶段）** | 按需为阀门、压力表、电气柜替换高细节 `.dae` 视觉 Mesh，保持简化 Box/Cylinder `<collision>` 不变 | RTF 下降 ≤ 5%，所有 M4 感知评测指标不退化 |
