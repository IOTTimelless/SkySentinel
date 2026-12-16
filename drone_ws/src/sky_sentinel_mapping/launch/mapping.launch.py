"""Launch SkySentinel mapping infrastructure (world anchor and map snapshot service)."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = Path(get_package_share_directory("sky_sentinel_mapping"))
    default_params = str(pkg_share / "config" / "mapping_default.yaml")

    return LaunchDescription([
        DeclareLaunchArgument("params_file", default_value=default_params),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("enable_world_anchor", default_value="true"),
        DeclareLaunchArgument("enable_snapshot_service", default_value="true"),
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
        Node(
            package="sky_sentinel_mapping",
            executable="map_snapshot_node",
            name="sky_sentinel_map_snapshot",
            output="screen",
            condition=IfCondition(LaunchConfiguration("enable_snapshot_service")),
            parameters=[
                LaunchConfiguration("params_file"),
                {"use_sim_time": LaunchConfiguration("use_sim_time")},
            ],
        ),
    ])
