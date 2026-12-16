"""ROS 2 Launch file for SkySentinel motion control node (loads motion_default.yaml, defaults to OBSERVE_ONLY)."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = Path(get_package_share_directory('sky_sentinel_motion'))
    default_params = str(pkg_share / 'config' / 'motion_default.yaml')

    params_file_arg = DeclareLaunchArgument('params_file', default_value=default_params)
    mode_arg = DeclareLaunchArgument('mode', default_value='OBSERVE_ONLY')
    use_sim_time_arg = DeclareLaunchArgument('use_sim_time', default_value='true')
    px4_workdir_arg = DeclareLaunchArgument('px4_workdir', default_value='')
    test_id_arg = DeclareLaunchArgument('test_id', default_value='motion_observe_launch')

    node = Node(
        package='sky_sentinel_motion',
        executable='motion_node',
        name='sky_sentinel_motion_node',
        output='screen',
        parameters=[
            LaunchConfiguration('params_file'),
            {
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'mode': LaunchConfiguration('mode'),
                'enable_real_control': False,
                'auto_write_px4_parameters': False,
                'px4_workdir': LaunchConfiguration('px4_workdir'),
                'test_id': LaunchConfiguration('test_id'),
            },
        ],
    )

    return LaunchDescription([
        params_file_arg,
        mode_arg,
        use_sim_time_arg,
        px4_workdir_arg,
        test_id_arg,
        node,
    ])
