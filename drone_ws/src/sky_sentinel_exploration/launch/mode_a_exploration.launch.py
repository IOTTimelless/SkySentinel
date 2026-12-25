"""SkySentinel M1 Mode A exploration launch reusing Underlay FUEL packages (NO PX4 control)."""
from math import pi
from pathlib import Path
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def _load_tunnel_config() -> dict:
    """Load canonical Mode A tunnel configuration from share/sky_sentinel_exploration/config."""
    try:
        cfg_path = Path(get_package_share_directory("sky_sentinel_exploration")) / "config" / "mode_a_tunnel.yaml"
    except Exception:
        cfg_path = Path(__file__).resolve().parent.parent / "config" / "mode_a_tunnel.yaml"
    with cfg_path.open("r", encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    return data.get("mode_a_adaptation", {})


def _prepare_tsp_dir() -> str:
    """Create a writable SkySentinel-owned LKH TSP dir without touching mid360-uav-sim."""
    tsp_dir = Path("/tmp/skysentinel_lkh_tsp")
    tsp_dir.mkdir(parents=True, exist_ok=True)
    par_file = tsp_dir / "single.par"
    par_file.write_text(
        f"PROBLEM_FILE = {tsp_dir}/single.tsp\n"
        "GAIN23 = NO\n"
        f"OUTPUT_TOUR_FILE = {tsp_dir}/single.txt\n"
        "RUNS = 1\n",
        encoding="utf-8",
    )
    return str(tsp_dir)


def generate_launch_description():
    cfg = _load_tunnel_config()
    sdf_cfg = cfg.get("sdf_map", {})
    planner_cfg = cfg.get("planner", {})
    term_cfg = cfg.get("termination", {})

    declared_arguments = [
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("explorer_backend", default_value="native"),
        # Default 0.14 m matches FAST-LIO2 (body == ros_imu_link); kinematic backend passes 0.16 m.
        DeclareLaunchArgument(
            "sensor_z_offset",
            default_value=str(cfg.get("lidar_to_imu_z_offset_m", 0.14)),
        ),
        DeclareLaunchArgument("map_size_x", default_value=str(sdf_cfg.get("map_size_x", 76.0))),
        DeclareLaunchArgument("map_size_y", default_value=str(sdf_cfg.get("map_size_y", 32.0))),
        DeclareLaunchArgument("map_size_z", default_value=str(sdf_cfg.get("map_size_z", 6.0))),
        DeclareLaunchArgument("resolution", default_value=str(sdf_cfg.get("resolution", 0.15))),
        DeclareLaunchArgument("box_min_x", default_value=str(sdf_cfg.get("box_min_x", -3.0))),
        DeclareLaunchArgument("box_min_y", default_value=str(sdf_cfg.get("box_min_y", -11.0))),
        DeclareLaunchArgument("box_min_z", default_value=str(sdf_cfg.get("box_min_z", 0.75))),
        DeclareLaunchArgument("box_max_x", default_value=str(sdf_cfg.get("box_max_x", 34.0))),
        DeclareLaunchArgument("box_max_y", default_value=str(sdf_cfg.get("box_max_y", 11.0))),
        DeclareLaunchArgument("box_max_z", default_value=str(sdf_cfg.get("box_max_z", 3.2))),
        DeclareLaunchArgument(
            "obstacles_inflation_xy",
            default_value=str(sdf_cfg.get("obstacles_inflation_xy", 0.55)),
        ),
        DeclareLaunchArgument(
            "obstacles_inflation_z",
            default_value=str(sdf_cfg.get("obstacles_inflation_z", 0.25)),
        ),
        DeclareLaunchArgument("max_vel", default_value=str(planner_cfg.get("max_vel", 0.55))),
        DeclareLaunchArgument("max_acc", default_value=str(planner_cfg.get("max_acc", 0.6))),
        DeclareLaunchArgument("auto_trigger", default_value="true"),
        DeclareLaunchArgument("max_duration_s", default_value=str(term_cfg.get("max_duration_s", 120.0))),
        DeclareLaunchArgument(
            "coverage_target_ratio",
            default_value=str(term_cfg.get("coverage_target_ratio", 0.85)),
        ),
        DeclareLaunchArgument(
            "no_frontier_idle_s",
            default_value=str(term_cfg.get("no_frontier_idle_s", 18.0)),
        ),
        DeclareLaunchArgument(
            "planning_stall_s",
            default_value=str(term_cfg.get("planning_stall_s", 30.0)),
        ),
        DeclareLaunchArgument("origin_x", default_value=str(cfg.get("origin_x", 4.0))),
        DeclareLaunchArgument("origin_y", default_value=str(cfg.get("origin_y", 14.0))),
        DeclareLaunchArgument("origin_z", default_value=str(cfg.get("origin_z", 0.055))),
        DeclareLaunchArgument("world_anchor", default_value=""),
        DeclareLaunchArgument("explore_bounds_local", default_value=""),
        DeclareLaunchArgument("box_min_world_x", default_value="1.0"),
        DeclareLaunchArgument("box_min_world_y", default_value="3.0"),
        DeclareLaunchArgument("box_min_world_z", default_value="0.2"),
        DeclareLaunchArgument("box_max_world_x", default_value="38.0"),
        DeclareLaunchArgument("box_max_world_y", default_value="25.0"),
        DeclareLaunchArgument("box_max_world_z", default_value="3.5"),
        DeclareLaunchArgument("report_path", default_value=""),
        DeclareLaunchArgument("shutdown_on_terminate", default_value="false"),
        DeclareLaunchArgument("stop_stack_on_supervisor_exit", default_value="false"),
        DeclareLaunchArgument("wait_for_map_handover", default_value="false"),
    ]

    use_sim_time = LaunchConfiguration("use_sim_time")

    is_native = IfCondition(
        PythonExpression(["'", LaunchConfiguration("explorer_backend"), "' == 'native'"])
    )
    is_fuel = IfCondition(
        PythonExpression(["'", LaunchConfiguration("explorer_backend"), "' != 'native'"])
    )

    # 1. Reused Underlay fuel_input_bridge (/Odometry -> /fuel/map_pose with offset from the selected odometry reference)
    fuel_input_bridge = Node(
        package="my_mission",
        executable="fuel_input_bridge",
        name="fuel_input_bridge",
        output="screen",
        condition=is_fuel,
        parameters=[{"use_sim_time": use_sim_time, "sensor_z_offset": LaunchConfiguration("sensor_z_offset")}],
    )

    # 2. Reused Underlay waypoint_generator (/move_base_simple/goal -> /waypoint_generator/waypoints)
    waypoint_generator = Node(
        package="waypoint_generator",
        executable="waypoint_generator",
        name="waypoint_generator",
        output="screen",
        condition=is_fuel,
        remappings=[
            ("~/odom", "/Odometry"),
            ("~/goal", "/move_base_simple/goal"),
            ("~/traj_start_trigger", "/traj_start_trigger"),
        ],
        parameters=[
            {"waypoint_type": "point", "use_sim_time": use_sim_time},
        ],
    )

    # 3. Reused Underlay FUEL exploration_node configured for SkySentinel utility tunnel
    fuel_params = {
        "sdf_map.resolution": LaunchConfiguration("resolution"),
        "sdf_map.map_size_x": LaunchConfiguration("map_size_x"),
        "sdf_map.map_size_y": LaunchConfiguration("map_size_y"),
        "sdf_map.map_size_z": LaunchConfiguration("map_size_z"),
        "sdf_map.obstacles_inflation_xy": LaunchConfiguration("obstacles_inflation_xy"),
        "sdf_map.obstacles_inflation_z": LaunchConfiguration("obstacles_inflation_z"),
        "sdf_map.local_bound_inflate": 0.5,
        "sdf_map.local_map_margin": 50,
        "sdf_map.ground_height": -0.5,
        "sdf_map.default_dist": 0.0,
        "sdf_map.p_hit": 0.65,
        "sdf_map.p_miss": 0.35,
        "sdf_map.p_min": 0.12,
        "sdf_map.p_max": 0.90,
        "sdf_map.p_occ": 0.80,
        "sdf_map.min_ray_length": 0.5,
        "sdf_map.max_ray_length": 5.0,
        "sdf_map.virtual_ceil_height": -10.0,
        "sdf_map.optimistic": False,
        "sdf_map.signed_dist": False,
        "sdf_map.box_min_x": LaunchConfiguration("box_min_x"),
        "sdf_map.box_min_y": LaunchConfiguration("box_min_y"),
        "sdf_map.box_min_z": LaunchConfiguration("box_min_z"),
        "sdf_map.box_max_x": LaunchConfiguration("box_max_x"),
        "sdf_map.box_max_y": LaunchConfiguration("box_max_y"),
        "sdf_map.box_max_z": LaunchConfiguration("box_max_z"),
        "map_ros.cx": 321.04638671875,
        "map_ros.cy": 243.44969177246094,
        "map_ros.fx": 387.229248046875,
        "map_ros.fy": 387.229248046875,
        "map_ros.depth_filter_maxdist": 5.0,
        "map_ros.depth_filter_mindist": 0.2,
        "map_ros.depth_filter_margin": 2,
        "map_ros.k_depth_scaling_factor": 1000.0,
        "map_ros.skip_pixel": 2,
        "map_ros.esdf_slice_height": 0.3,
        "map_ros.visualization_truncate_height": 4.2,
        "map_ros.visualization_truncate_low": -1.0,
        "map_ros.show_occ_time": False,
        "map_ros.show_esdf_time": False,
        "map_ros.show_all_map": False,
        "map_ros.frame_id": "camera_init",
        "fsm.thresh_replan1": 0.5,
        "fsm.thresh_replan2": 0.5,
        "fsm.thresh_replan3": 1.5,
        "fsm.replan_time": 0.2,
        "exploration.refine_local": True,
        "exploration.refined_num": 7,
        "exploration.refined_radius": 5.0,
        "exploration.max_decay": 0.8,
        "exploration.top_view_num": 15,
        "exploration.vm": LaunchConfiguration("max_vel"),
        "exploration.am": LaunchConfiguration("max_acc"),
        "exploration.yd": 60.0 * pi / 180.0,
        "exploration.ydd": 90.0 * pi / 180.0,
        "exploration.w_dir": 1.5,
        "exploration.tsp_dir": _prepare_tsp_dir(),
        "exploration.relax_time": 1.0,
        "frontier.cluster_min": 20,
        "frontier.cluster_size_xy": 2.0,
        "frontier.cluster_size_z": 10.0,
        "frontier.min_candidate_dist": 0.75,
        "frontier.min_candidate_clearance": 0.10,
        "frontier.candidate_dphi": 15.0 * pi / 180.0,
        "frontier.candidate_rnum": 3,
        "frontier.candidate_rmin": 0.5,
        "frontier.candidate_rmax": 1.5,
        "frontier.down_sample": 3,
        "frontier.min_visib_num": 3,
        "frontier.use_360_lidar": True,
        "frontier.min_view_finish_fraction": 0.2,
        "perception_utils.top_angle": 0.56125,
        "perception_utils.left_angle": 0.69222,
        "perception_utils.right_angle": 0.68901,
        "perception_utils.max_dist": 4.5,
        "perception_utils.vis_dist": 1.0,
        "heading_planner.yaw_diff": 30.0 * pi / 180.0,
        "heading_planner.half_vert_num": 5,
        "heading_planner.lambda1": 2.0,
        "heading_planner.lambda2": 1.0,
        "heading_planner.max_yaw_rate": 10.0 * pi / 180.0,
        "heading_planner.w": 20000.0,
        "heading_planner.weight_type": 1,
        "manager.max_vel": LaunchConfiguration("max_vel"),
        "manager.max_acc": LaunchConfiguration("max_acc"),
        "manager.max_jerk": 4.0,
        "manager.dynamic_environment": 0,
        "manager.local_segment_length": 6.0,
        "manager.clearance_threshold": 0.2,
        "manager.control_points_distance": 0.35,
        "manager.use_geometric_path": True,
        "manager.use_kinodynamic_path": True,
        "manager.use_topo_path": True,
        "manager.use_optimization": True,
        "manager.use_active_perception": True,
        "manager.min_time": True,
        "search.max_tau": 0.8,
        "search.init_max_tau": 1.0,
        "search.max_vel": LaunchConfiguration("max_vel"),
        "search.vel_margin": 0.25,
        "search.max_acc": LaunchConfiguration("max_acc"),
        "search.w_time": 10.0,
        "search.horizon": 5.0,
        "search.lambda_heu": 10.0,
        "search.resolution_astar": 0.025,
        "search.time_resolution": 0.8,
        "search.margin": 0.2,
        "search.allocate_num": 100000,
        "search.check_num": 10,
        "search.optimistic": False,
        "astar.lambda_heu": 10000.0,
        "astar.resolution_astar": 0.2,
        "astar.allocate_num": 1000000,
        "astar.max_search_time": 0.002,
        "optimization.ld_smooth": 20.0,
        "optimization.ld_dist": 10.0,
        "optimization.ld_feasi": 2.0,
        "optimization.ld_start": 100.0,
        "optimization.ld_end": 0.5,
        "optimization.ld_guide": 1.5,
        "optimization.ld_waypt": 0.3,
        "optimization.ld_view": 0.0,
        "optimization.ld_time": 1.0,
        "optimization.dist0": 0.85,
        "optimization.max_vel": LaunchConfiguration("max_vel"),
        "optimization.max_acc": LaunchConfiguration("max_acc"),
        "optimization.algorithm1": 15,
        "optimization.algorithm2": 11,
        "optimization.max_iteration_num1": 2,
        "optimization.max_iteration_num2": 2000,
        "optimization.max_iteration_num3": 200,
        "optimization.max_iteration_num4": 200,
        "optimization.max_iteration_time1": 0.0001,
        "optimization.max_iteration_time2": 0.005,
        "optimization.max_iteration_time3": 0.003,
        "optimization.max_iteration_time4": 0.003,
        "bspline.limit_vel": LaunchConfiguration("max_vel"),
        "bspline.limit_acc": LaunchConfiguration("max_acc"),
        "bspline.limit_ratio": 1.1,
        "use_sim_time": use_sim_time,
    }

    exploration_node = Node(
        package="exploration_manager",
        executable="exploration_node",
        name="exploration_node",
        output="screen",
        condition=is_fuel,
        remappings=[
            ("/odom_world", "/Odometry"),
            ("/map_ros/pose", "/fuel/map_pose"),
            ("/map_ros/depth", "/fuel/depth_unused"),
            ("/map_ros/cloud", "/cloud_registered"),
        ],
        parameters=[fuel_params],
    )

    # 4. Reused Underlay traj_server (/planning/bspline -> /planning/pos_cmd)
    traj_server = Node(
        package="plan_manage",
        executable="traj_server",
        name="traj_server",
        output="screen",
        condition=is_fuel,
        remappings=[
            ("/odom_world", "/Odometry"),
            ("/position_cmd", "/planning/pos_cmd"),
        ],
        parameters=[
            {
                "traj_server.time_forward": 1.5,
                "traj_server.pub_traj_id": 4,
                "traj_server.init_x": 0.0,
                "traj_server.init_y": 0.0,
                "traj_server.init_z": 1.45,
                "use_sim_time": use_sim_time,
            }
        ],
    )

    # 5. SkySentinel M1 Mode A supervisor (history, coverage, termination, control isolation)
    supervisor = Node(
        package="sky_sentinel_exploration",
        executable="exploration_supervisor",
        name="mode_a_exploration_supervisor",
        output="screen",
        condition=is_fuel,
        parameters=[
            {
                "enable_real_control": False,
                "auto_trigger": LaunchConfiguration("auto_trigger"),
                "max_duration_s": LaunchConfiguration("max_duration_s"),
                "coverage_target_ratio": LaunchConfiguration("coverage_target_ratio"),
                "no_frontier_idle_s": LaunchConfiguration("no_frontier_idle_s"),
                "planning_stall_s": LaunchConfiguration("planning_stall_s"),
                "origin_x": LaunchConfiguration("origin_x"),
                "origin_y": LaunchConfiguration("origin_y"),
                "origin_z": LaunchConfiguration("origin_z"),
                "box_min_world_x": LaunchConfiguration("box_min_world_x"),
                "box_min_world_y": LaunchConfiguration("box_min_world_y"),
                "box_min_world_z": LaunchConfiguration("box_min_world_z"),
                "box_max_world_x": LaunchConfiguration("box_max_world_x"),
                "box_max_world_y": LaunchConfiguration("box_max_world_y"),
                "box_max_world_z": LaunchConfiguration("box_max_world_z"),
                "report_path": LaunchConfiguration("report_path"),
                "shutdown_on_terminate": LaunchConfiguration("shutdown_on_terminate"),
                "wait_for_map_handover": LaunchConfiguration("wait_for_map_handover"),
                "use_sim_time": use_sim_time,
            }
        ],
    )

    # 6. SkySentinel Native Frontier Explorer (default loop-free autonomous exploration via Motion ExecutePath)
    native_explorer = Node(
        package="sky_sentinel_exploration",
        executable="native_explorer_node",
        name="native_explorer_node",
        output="screen",
        condition=is_native,
        parameters=[
            {
                "enable_real_control": False,
                "auto_trigger": LaunchConfiguration("auto_trigger"),
                "max_duration_s": LaunchConfiguration("max_duration_s"),
                "coverage_target_ratio": LaunchConfiguration("coverage_target_ratio"),
                "no_frontier_idle_s": 12.0,
                "origin_x": LaunchConfiguration("origin_x"),
                "origin_y": LaunchConfiguration("origin_y"),
                "origin_z": LaunchConfiguration("origin_z"),
                "box_min_world_x": LaunchConfiguration("box_min_world_x"),
                "box_min_world_y": LaunchConfiguration("box_min_world_y"),
                "box_min_world_z": LaunchConfiguration("box_min_world_z"),
                "box_max_world_x": LaunchConfiguration("box_max_world_x"),
                "box_max_world_y": LaunchConfiguration("box_max_world_y"),
                "box_max_world_z": LaunchConfiguration("box_max_world_z"),
                "cruise_z_m": 1.50,
                "max_speed_mps": 0.65,
                "safe_clearance_m": 0.65,
                "resolution_m": 0.25,
                "report_path": LaunchConfiguration("report_path"),
                "use_sim_time": use_sim_time,
            }
        ],
    )

    def _apply_profile_overrides(context):
        anchor_raw = context.launch_configurations.get("world_anchor", "").strip()
        if anchor_raw:
            parts = [float(x) for x in anchor_raw.strip("[]").replace(",", " ").split() if x]
            if len(parts) == 3:
                for axis, val in zip("xyz", parts):
                    context.launch_configurations[f"origin_{axis}"] = str(val)
        bounds_raw = context.launch_configurations.get("explore_bounds_local", "").strip()
        if bounds_raw:
            parts = [float(x) for x in bounds_raw.strip("[]").replace(",", " ").split() if x]
            if len(parts) == 6:
                ax = float(context.launch_configurations.get("origin_x", "0.0"))
                ay = float(context.launch_configurations.get("origin_y", "0.0"))
                az = float(context.launch_configurations.get("origin_z", "0.0"))
                for side, b in (("min", parts[:3]), ("max", parts[3:6])):
                    for axis, val, offset in zip("xyz", b, (ax, ay, az)):
                        context.launch_configurations[f"box_{side}_{axis}"] = str(val)
                        context.launch_configurations[f"box_{side}_world_{axis}"] = str(val + offset)
        return []

    return LaunchDescription(
        declared_arguments
        + [
            OpaqueFunction(function=_apply_profile_overrides),
            fuel_input_bridge,
            waypoint_generator,
            exploration_node,
            traj_server,
            RegisterEventHandler(
                OnProcessExit(
                    target_action=supervisor,
                    on_exit=[EmitEvent(event=Shutdown(reason="Mode A supervisor exited"))],
                ),
                condition=IfCondition(LaunchConfiguration("stop_stack_on_supervisor_exit")),
            ),
            supervisor,
            native_explorer,
        ]
    )
