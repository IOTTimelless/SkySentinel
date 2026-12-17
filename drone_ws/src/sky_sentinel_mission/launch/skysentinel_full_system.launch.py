"""Unified SkySentinel full-system launch supporting KINEMATIC, OBSERVE_ONLY, and PX4 SITL backends.

Guarantees single motion authority: exactly ONE motion backend node is launched based on
`motion_backend`:
- kinematic    : sky_sentinel_motion/kinematic_driver_node (fast regression, zero /fmu/in/*)
- observe_only : sky_sentinel_motion/sitl_motion_node in OBSERVE_ONLY mode (zero /fmu/in/*)
- sitl_control : sky_sentinel_motion/sitl_motion_node in gated SITL_CONTROL mode (requires px4_workdir)
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EqualsSubstitution, LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    desc_share = Path(get_package_share_directory('sky_sentinel_description'))
    perc_share = Path(get_package_share_directory('sky_sentinel_perception'))
    mission_share = Path(get_package_share_directory('sky_sentinel_mission'))

    default_mission_cfg = str(mission_share / 'config' / 'inspection_mission_default.yaml')
    backend = LaunchConfiguration('motion_backend')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('motion_backend', default_value='kinematic'),
        DeclareLaunchArgument('px4_workdir', default_value=''),
        DeclareLaunchArgument('map_bt_path', default_value=''),
        DeclareLaunchArgument('mission_config', default_value=default_mission_cfg),
        DeclareLaunchArgument('output_dir', default_value='/workspace/SkySentinel/logs/m6_mission'),
        DeclareLaunchArgument('max_speed_mps', default_value='2.5'),
        DeclareLaunchArgument('sitl_max_speed_mps', default_value='0.50'),

        # 1. Robot URDF/TF description
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(desc_share / 'launch' / 'robot_description.launch.py')),
            launch_arguments={'use_sim_time': LaunchConfiguration('use_sim_time')}.items(),
        ),

        # 2a. KINEMATIC simulation motion backend
        Node(
            package='sky_sentinel_motion',
            executable='kinematic_driver_node',
            name='sky_sentinel_kinematic_driver',
            output='screen',
            condition=IfCondition(EqualsSubstitution(backend, 'kinematic')),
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

        # 2b. OBSERVE_ONLY PX4 motion backend (read-only, ZERO /fmu/in/* publishers)
        Node(
            package='sky_sentinel_motion',
            executable='sitl_motion_node',
            name='sky_sentinel_sitl_motion_node',
            output='screen',
            condition=IfCondition(EqualsSubstitution(backend, 'observe_only')),
            parameters=[{
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'mode': 'OBSERVE_ONLY',
                'enable_real_control': False,
                'enable_sitl_control': False,
                'px4_workdir': LaunchConfiguration('px4_workdir'),
                'telemetry_dir': LaunchConfiguration('output_dir'),
            }],
        ),

        # 2c. Gated PX4 SITL motion backend (real PX4 SITL + FAST-LIO2 closed-loop)
        Node(
            package='sky_sentinel_motion',
            executable='sitl_motion_node',
            name='sky_sentinel_sitl_motion_node',
            output='screen',
            condition=IfCondition(EqualsSubstitution(backend, 'sitl_control')),
            parameters=[{
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'mode': 'SITL_CONTROL',
                'enable_real_control': False,
                'enable_sitl_control': True,
                'px4_workdir': LaunchConfiguration('px4_workdir'),
                'telemetry_dir': LaunchConfiguration('output_dir'),
                'default_max_speed_mps': LaunchConfiguration('sitl_max_speed_mps'),
            }],
        ),

        # 3. Formal M4 visual perception & anomaly diagnosis node
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(perc_share / 'launch' / 'perception.launch.py')),
            launch_arguments={'use_sim_time': LaunchConfiguration('use_sim_time')}.items(),
        ),

        # 4. Formal M5/M6 multi-target industrial inspection mission node (unified motion interface)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(mission_share / 'launch' / 'inspection_mission.launch.py')),
            launch_arguments={
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'mission_config': LaunchConfiguration('mission_config'),
                'output_dir': LaunchConfiguration('output_dir'),
                'map_bt_path': LaunchConfiguration('map_bt_path'),
                'auto_start': 'false',
            }.items(),
        ),
    ])
