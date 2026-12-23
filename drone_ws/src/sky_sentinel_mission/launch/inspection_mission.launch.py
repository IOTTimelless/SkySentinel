"""Launch SkySentinel autonomous industrial inspection mission node (unified motion interface)."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = Path(get_package_share_directory('sky_sentinel_mission'))
    default_cfg = str(pkg_share / 'config' / 'inspection_mission_default.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('mission_config', default_value=default_cfg),
        DeclareLaunchArgument('output_dir', default_value='logs/m5_mission'),
        DeclareLaunchArgument('auto_start', default_value='false'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('motion_interface', default_value='unified'),
        DeclareLaunchArgument('auto_takeoff', default_value='true'),
        DeclareLaunchArgument('auto_land', default_value='true'),
        DeclareLaunchArgument('map_bt_path', default_value=''),
        DeclareLaunchArgument('require_navigation', default_value='false'),
        DeclareLaunchArgument('navigation_only', default_value='false'),
        DeclareLaunchArgument('use_exploration_snapshot', default_value='false'),
        DeclareLaunchArgument('origin_x', default_value='4.0'),
        DeclareLaunchArgument('origin_y', default_value='14.0'),
        DeclareLaunchArgument('origin_z', default_value='0.055'),
        Node(
            package='sky_sentinel_mission',
            executable='inspection_mission_node',
            name='sky_sentinel_inspection_mission_node',
            output='screen',
            parameters=[{
                'mission_config': LaunchConfiguration('mission_config'),
                'output_dir': LaunchConfiguration('output_dir'),
                'auto_start': LaunchConfiguration('auto_start'),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'motion_interface': LaunchConfiguration('motion_interface'),
                'auto_takeoff': LaunchConfiguration('auto_takeoff'),
                'auto_land': LaunchConfiguration('auto_land'),
                'map_bt_path': LaunchConfiguration('map_bt_path'),
                'require_navigation': LaunchConfiguration('require_navigation'),
                'navigation_only': LaunchConfiguration('navigation_only'),
                'use_exploration_snapshot': LaunchConfiguration('use_exploration_snapshot'),
                'origin_x': LaunchConfiguration('origin_x'),
                'origin_y': LaunchConfiguration('origin_y'),
                'origin_z': LaunchConfiguration('origin_z'),
            }],
        ),
    ])
