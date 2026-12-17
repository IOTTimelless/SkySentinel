# 运行时数据流与 ROS 2 接口对照表

> 本文档所有节点名、Topic、Service 与消息类型均直接提取自 `drone_ws/src/` 真实源码。

## 1. 图二：源码级运行时数据流图

```mermaid
flowchart LR
  subgraph SIM["仿真与感知源"]
    GZ["Gazebo Classic 11\n/clock, /livox/lidar/pointcloud\n/drone/imu/data, /camera/image_raw"]
    LIO["FAST-LIO2\n/Odometry, /cloud_registered"]
    PX4["PX4 SITL (XRCE-DDS)\n/fmu/out/*  <-->  /fmu/in/*"]
    OCTO["OctoMap Server\n/octomap_binary (GetOctomap)"]
  end

  subgraph MAP_EXP["Mapping & Exploration"]
    WA["world_anchor_node\nTF: world -> camera_init"]
    SNAP["map_snapshot_node\nSrv: /sky_sentinel/mapping/save_snapshot"]
    EXPSUP["exploration_supervisor\nPub: /sky_sentinel/mode_a/status\nPub: /move_base_simple/goal"]
  end

  subgraph NAV_MOD["Navigation"]
    PLAN["planning_worker_node\nSub/Pub: candidate route\n+ MissionNavigator (in-process)"]
  end

  subgraph MISS_MOD["Mission"]
    INSP["inspection_mission_node\nSrv: /sky_sentinel/mission/trigger\nPub: /sky_sentinel/mission/summary"]
    ORCH["mission_orchestrator_node\nSrv: /sky_sentinel/mission/{status,cancel}\nPub: /sky_sentinel/mission/state"]
  end

  subgraph PERC_MOD["Perception (Zero GT)"]
    PERC["perception_node\nSrv: /sky_sentinel/perception/inspect_device\nPub: /sky_sentinel/perception/result"]
  end

  subgraph MOT_MOD["Motion (唯一运动控制层)"]
    KIN["kinematic_driver_node\n(KINEMATIC)"]
    OBS["motion_node\n(OBSERVE_ONLY, 0 /fmu/in/*)"]
    SITL["sitl_motion_node\n(SITL_CONTROL, fail-closed)"]
    BRIDGE["lio_px4_bridge_node\n(/Odometry -> PX4 EV)"]
  end

  GZ --> LIO
  GZ -->|"/camera/image_raw\n/camera/camera_info"| PERC
  LIO -->|"/Odometry"| WA
  LIO -->|"/Odometry"| INSP
  LIO -->|"/Odometry"| BRIDGE
  LIO -->|"/Odometry"| SITL
  LIO -->|"/Odometry"| OBS
  OCTO -->|"/octomap_binary"| SNAP
  OCTO -->|"/octomap_binary"| ORCH
  EXPSUP -->|"/sky_sentinel/mode_a/status"| ORCH

  INSP -->|"MissionNavigator\n(Volume + LayeredGlobalPlanner)"| PLAN
  INSP -->|"/sky_sentinel/perception/inspect_device\n(InspectDevice.srv)"| PERC
  PERC -->|"/sky_sentinel/perception/result\n(PerceptionResult)"| INSP

  INSP -->|"/sky_sentinel/motion/execute_path\n(ExecutePath.srv)"| KIN
  INSP -->|"/sky_sentinel/motion/command\n(MotionCommand.srv)"| KIN
  INSP -->|"/sky_sentinel/motion/execute_path\n(ExecutePath.srv)"| SITL
  INSP -->|"/sky_sentinel/motion/command\n(MotionCommand.srv)"| SITL

  KIN -->|"/sky_sentinel/motion/status\n(MotionStatus)"| INSP
  SITL -->|"/sky_sentinel/motion/status\n(MotionStatus)"| INSP
  OBS -.->|"/sky_sentinel/motion/status\n(只读 MotionStatus)"| INSP

  KIN -->|"/set_entity_state"| GZ
  BRIDGE -->|"/fmu/in/vehicle_visual_odometry"| PX4
  SITL -->|"/fmu/in/{offboard_control_mode,\ntrajectory_setpoint,vehicle_command}"| PX4
  PX4 -->|"/fmu/out/{vehicle_status,vehicle_local_position,\nvehicle_command_ack,vehicle_land_detected,\nvehicle_attitude,timesync_status}"| SITL
  PX4 -.->|"/fmu/out/*"| OBS
```

## 2. 实际 ROS 2 节点与 Topic / Service 对照表

> 当前系统全部跨模块同步调用使用 **ROS 2 Service** 与 **Topic**（尚未使用 ROS 2 Action，不虚构 Action 接口）。

| 节点可执行名 | 源码位置 | 订阅 Topics | 发布 Topics | 提供 Services | 调用 Clients |
|---|---|---|---|---|---|
| `world_anchor_node` | `sky_sentinel_mapping/.../ros_interface/world_anchor_node.py` | `gt_topic`, `odom_topic` (`Odometry`) | 静态 TF `world → camera_init` | — | — |
| `map_snapshot_node` | `sky_sentinel_mapping/.../ros_interface/map_snapshot_node.py` | — | — | `/sky_sentinel/mapping/save_snapshot` (`Trigger`) | `/octomap_binary` (`GetOctomap`) |
| `exploration_supervisor` | `sky_sentinel_exploration/.../ros_interface/exploration_supervisor.py` | `/clock`, `/Odometry`, `/cloud_registered`, `/sdf_map/occupancy_local`, `/planning/bspline`, `/planning/pos_cmd`, `/planning_vis/frontier` | `/move_base_simple/goal` (`PoseStamped`), `/sky_sentinel/mode_a/status` (`String`) | — | — |
| `planning_worker_node` | `sky_sentinel_navigation/.../ros_interface/planning_worker_node.py` | 规划请求话题 (`String`) | 候选路径话题 (`String`) | — | — |
| `kinematic_driver_node` | `sky_sentinel_motion/.../backends/kinematic/driver_node.py` | `/planning/pos_cmd` (门控), `lidar_topic` (`PointCloud2`) | `/Odometry`, `/cloud_registered`, `/sky_sentinel/motion/status` (`MotionStatus`), TF | `/sky_sentinel/motion/command` (`MotionCommand`), `/sky_sentinel/motion/execute_path` (`ExecutePath`) | `/set_entity_state` (`SetEntityState`) |
| `motion_node` (`motion_test_node`) | `sky_sentinel_motion/.../backends/observe_only/observe_node.py` | `/clock`, `lidar_topic`, `imu_topic`, `lio_odom_topic`, `gt_imu_topic` (仅评估), `/fmu/out/*` | `/sky_sentinel/motion/status` (`MotionStatus`), RViz 诊断/轨迹（**零 `/fmu/in/*`**） | — | — |
| `sitl_motion_node` | `sky_sentinel_motion/.../backends/px4_sitl/sitl_motion_node.py` | `/clock`, `lidar_topic`, `imu_topic`, `lio_odom_topic`, `gt_imu_topic` (仅评估), `/fmu/out/*`, `/planning/pos_cmd` (门控) | `/sky_sentinel/motion/status` (`MotionStatus`), 授权后 `/fmu/in/*`, RViz 诊断/轨迹 | `/sky_sentinel/motion/command` (`MotionCommand`), `/sky_sentinel/motion/execute_path` (`ExecutePath`) | — |
| `lio_px4_bridge_node` | `sky_sentinel_motion/.../backends/px4_sitl/lio_px4_bridge.py` | `/Odometry` (`Odometry`) | `/fmu/in/vehicle_visual_odometry` (`VehicleOdometry`) | — | — |
| `perception_node` | `sky_sentinel_perception/.../ros_interface/perception_node.py` | `/camera/image_raw` (`Image`), `/camera/camera_info` (`CameraInfo`) | `/sky_sentinel/perception/result` (`PerceptionResult`), `/sky_sentinel/perception/annotated_image` (`Image`), `/sky_sentinel/perception/markers` (`MarkerArray`) | `/sky_sentinel/perception/inspect_device` (`InspectDevice`) | `/camera/capture` (`Trigger`) |
| `inspection_mission_node` | `sky_sentinel_mission/.../ros_interface/inspection_mission_node.py` | `/Odometry`, `/sky_sentinel/motion/status` (`MotionStatus`) | `/sky_sentinel/mission/summary` (`MissionSummary`), `/sky_sentinel/mission/inspection_markers`, `/sky_sentinel/mission/planned_path` | `/sky_sentinel/mission/trigger` (`TriggerMission`) | `/sky_sentinel/perception/inspect_device`, `/sky_sentinel/motion/command`, `/sky_sentinel/motion/execute_path` |
| `mission_orchestrator_node` | `sky_sentinel_mission/.../ros_interface/mission_orchestrator_node.py` | `/clock`, `/sky_sentinel/mode_a/status` | `/sky_sentinel/mission/state` (`String`), `/m3/view` (`Marker`) | `/sky_sentinel/mission/cancel`, `/sky_sentinel/mission/status` (`Trigger`) | `/octomap_binary` (`GetOctomap`) |
