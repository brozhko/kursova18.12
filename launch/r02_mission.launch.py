import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('uav_obstacle_avoidance')
    cfg_file = os.path.join(pkg_share, 'config', 'r02_params.yaml')
    scenario_arg = DeclareLaunchArgument('scenario_name', default_value='T3_static')
    smoothing_arg = DeclareLaunchArgument('smoothing_mode', default_value='until_converged')
    preflight_only_arg = DeclareLaunchArgument('preflight_only', default_value='false')
    results_dir_arg = DeclareLaunchArgument('results_dir', default_value='results')

    bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '--ros-args', '--log-level', 'WARN',
        ],
        output='screen',
    )
    mavros_node = Node(
        package='mavros',
        executable='mavros_node',
        arguments=['--ros-args', '--log-level', 'WARN'],
        parameters=[{
            'fcu_url': 'udp://:14550@',
            'gcs_url': '',
            'plugin_denylist': ['distance_sensor'],
        }],
        output='screen',
    )
    mission_node = Node(
        package='uav_obstacle_avoidance',
        executable='r02_mission_node',
        parameters=[cfg_file, {
            'scenario_name': LaunchConfiguration('scenario_name'),
            'smoothing_mode': LaunchConfiguration('smoothing_mode'),
            'preflight_only': LaunchConfiguration('preflight_only'),
            'results_dir': LaunchConfiguration('results_dir'),
        }],
        output='screen',
    )

    shutdown_on_finish = RegisterEventHandler(
        OnProcessExit(
            target_action=mission_node,
            on_exit=[Shutdown(reason='r02_mission_node завершив роботу')],
        )
    )

    return LaunchDescription([
        scenario_arg,
        smoothing_arg,
        preflight_only_arg,
        results_dir_arg,
        bridge_node,
        mavros_node,
        mission_node,
        shutdown_on_finish,
    ])
