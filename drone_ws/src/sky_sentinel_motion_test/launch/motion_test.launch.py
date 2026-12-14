"""ROS 2 Launch file for SkySentinel M0.6.2 motion test node (defaults to OBSERVE_ONLY)."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    mode_arg = DeclareLaunchArgument('mode', default_value='OBSERVE_ONLY')
    use_sim_time_arg = DeclareLaunchArgument('use_sim_time', default_value='true')
    px4_workdir_arg = DeclareLaunchArgument('px4_workdir', default_value='')
    test_id_arg = DeclareLaunchArgument('test_id', default_value='m062_observe_launch')

    node = Node(
        package='sky_sentinel_motion_test',
        executable='motion_test_node',
        name='sky_sentinel_motion_test_node',
        output='screen',
        parameters=[
            {
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'mode': LaunchConfiguration('mode'),
                'enable_real_control': False,
                'auto_write_px4_parameters': False,
                'px4_workdir': LaunchConfiguration('px4_workdir'),
                'test_id': LaunchConfiguration('test_id'),
            }
        ],
    )

    return LaunchDescription([
        mode_arg,
        use_sim_time_arg,
        px4_workdir_arg,
        test_id_arg,
        node,
    ])
