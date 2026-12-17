"""Launch SkySentinel M5 autonomous industrial inspection mission node."""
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
        DeclareLaunchArgument('output_dir', default_value='/workspace/SkySentinel/logs/m5_mission'),
        DeclareLaunchArgument('auto_start', default_value='false'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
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
            }],
        ),
    ])
