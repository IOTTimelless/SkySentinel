"""Launch SkySentinel navigation stack (planning worker + Underlay APF & global replan manager)."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = Path(get_package_share_directory('sky_sentinel_navigation'))
    default_params = str(pkg_share / 'config' / 'navigation_default.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('map_bt_path', default_value=''),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('start_underlay_apf', default_value='true'),
        # NOTE: my_mission/global_replan_manager is not registered in the current Underlay entry_points;
        # keep disabled by default unless an Underlay providing it is explicitly used.
        DeclareLaunchArgument('start_replan_manager', default_value='false'),
        Node(
            package='sky_sentinel_navigation',
            executable='planning_worker_node',
            name='sky_sentinel_planning_worker',
            output='screen',
            parameters=[
                LaunchConfiguration('params_file'),
                {
                    'use_sim_time': LaunchConfiguration('use_sim_time'),
                    'map_bt_path': LaunchConfiguration('map_bt_path'),
                },
            ],
        ),
        Node(
            package='my_mission',
            executable='local_cost_volume_apf',
            name='local_cost_volume_apf',
            output='screen',
            condition=IfCondition(LaunchConfiguration('start_underlay_apf')),
            parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
        ),
        Node(
            package='my_mission',
            executable='global_replan_manager',
            name='global_replan_manager',
            output='screen',
            condition=IfCondition(LaunchConfiguration('start_replan_manager')),
            parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
        ),
    ])
