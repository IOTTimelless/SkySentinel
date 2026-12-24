"""Launch SkySentinel mapping infrastructure (world anchor and map snapshot service)."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = Path(get_package_share_directory("sky_sentinel_mapping"))
    default_params = str(pkg_share / "config" / "mapping_default.yaml")

    use_sim_time = LaunchConfiguration("use_sim_time")
    live_octomap = IfCondition(LaunchConfiguration("enable_live_octomap"))
    rays = "/sky_sentinel/mapping/sensor_rays"
    return LaunchDescription([
        DeclareLaunchArgument("params_file", default_value=default_params),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("enable_world_anchor", default_value="true"),
        DeclareLaunchArgument("enable_snapshot_service", default_value="true"),
        DeclareLaunchArgument("enable_live_octomap", default_value="false"),
        Node(
            package="sky_sentinel_mapping",
            executable="sensor_ray_filter",
            condition=live_octomap,
            remappings=[("cloud_in", "/livox/lidar/pointcloud"), ("rays_out", rays)],
        ),
        Node(
            package="octomap_server",
            executable="octomap_server_node",
            condition=live_octomap,
            parameters=[{"use_sim_time": use_sim_time, "frame_id": "camera_init",
                         "base_frame_id": "body", "resolution": 0.15,
                         "sensor_model.max_range": 5.0,
                         # Disable latched topic re-serialization on every cloud to avoid
                         # ros-humble-octomap-server 2.3.1 startup/service deadlocks.
                         "latch": False}],
            remappings=[("cloud_in", rays)],
        ),
        Node(
            package="sky_sentinel_mapping",
            executable="world_anchor_node",
            name="sky_sentinel_world_anchor",
            output="screen",
            condition=IfCondition(LaunchConfiguration("enable_world_anchor")),
            parameters=[
                LaunchConfiguration("params_file"),
                {"use_sim_time": LaunchConfiguration("use_sim_time")},
            ],
        ),
        DeclareLaunchArgument("snapshot_dir", default_value=""),
        DeclareLaunchArgument("world_from_map_xyz", default_value=""),
        OpaqueFunction(function=_snapshot_node),
    ])


def _snapshot_node(context):
    overrides = {"use_sim_time": LaunchConfiguration("use_sim_time")}
    output = LaunchConfiguration("snapshot_dir").perform(context)
    if output:
        overrides["output_dir"] = output
    origin_raw = LaunchConfiguration("world_from_map_xyz").perform(context).strip()
    if origin_raw:
        parts = [float(p.strip()) for p in origin_raw.strip("[]").split(",") if p.strip()]
        if len(parts) != 3:
            raise ValueError(f"world_from_map_xyz must have 3 floats, got {origin_raw!r}")
        overrides["world_from_map_xyz"] = parts
    return [Node(
        package="sky_sentinel_mapping",
        executable="map_snapshot_node",
        name="sky_sentinel_map_snapshot",
        output="screen",
        condition=IfCondition(LaunchConfiguration("enable_snapshot_service")),
        parameters=[LaunchConfiguration("params_file"), overrides],
    )]
