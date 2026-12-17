"""Unified SkySentinel full-system launch (description + kinematic motion + perception + mission)."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    desc_share = Path(get_package_share_directory('sky_sentinel_description'))
    perc_share = Path(get_package_share_directory('sky_sentinel_perception'))
    mission_share = Path(get_package_share_directory('sky_sentinel_mission'))

    default_mission_cfg = str(mission_share / 'config' / 'inspection_mission_default.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('mission_config', default_value=default_mission_cfg),
        DeclareLaunchArgument('output_dir', default_value='/workspace/SkySentinel/logs/m6_mission'),
        DeclareLaunchArgument('max_speed_mps', default_value='2.5'),

        # 1. Robot URDF/TF description
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(desc_share / 'launch' / 'robot_description.launch.py')),
            launch_arguments={'use_sim_time': LaunchConfiguration('use_sim_time')}.items(),
        ),

        # 2. Unified simulation kinematic motion backend (single motion authority for M5/M6 sim)
        Node(
            package='sky_sentinel_motion',
            executable='kinematic_driver_node',
            name='sky_sentinel_kinematic_driver',
            output='screen',
            parameters=[{
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'origin_x': 4.0,
                'origin_y': 14.0,
                'origin_z': 0.055,
                'initial_hover_z_cam': 1.445,
                'max_speed_mps': LaunchConfiguration('max_speed_mps'),
                'max_z_cam': 3.4,
            }],
        ),

        # 3. Formal M4 visual perception & anomaly diagnosis node
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(perc_share / 'launch' / 'perception.launch.py')),
            launch_arguments={'use_sim_time': LaunchConfiguration('use_sim_time')}.items(),
        ),

        # 4. Formal M5/M6 multi-target industrial inspection mission node
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(mission_share / 'launch' / 'inspection_mission.launch.py')),
            launch_arguments={
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'mission_config': LaunchConfiguration('mission_config'),
                'output_dir': LaunchConfiguration('output_dir'),
                'auto_start': 'false',
            }.items(),
        ),
    ])
