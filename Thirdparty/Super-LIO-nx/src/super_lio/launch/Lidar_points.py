import os
import launch.logging
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    LogInfo,
    ExecuteProcess,
    RegisterEventHandler,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    super_lio_prefix = get_package_prefix('super_lio')
    super_lio_workspace = os.path.dirname(os.path.dirname(super_lio_prefix))
    pkg_super_lio = get_package_share_directory('super_lio')
    lio_config = os.path.join(pkg_super_lio, 'config', 'lidar_points.yaml')
    slam_config = os.path.join(pkg_super_lio, 'config', 'slam_toolbox.yaml')
    rviz_config_file = os.path.join(pkg_super_lio, 'rviz', 'lio.rviz')
    default_map_save_path = os.path.join(
        super_lio_workspace, 'src', 'super_lio', 'map', '2d_grid')
    map_save_directory = LaunchConfiguration('map_save_directory')
    grid_map_path = LaunchConfiguration('grid_map_path')

    declare_rviz_arg = DeclareLaunchArgument(
        'rviz',
        default_value='true',
        description='Whether to start RVIZ2'
    )

    declare_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulated clock from rosbag'
    )

    rviz_flag = LaunchConfiguration('rviz')
    use_sim_time = LaunchConfiguration('use_sim_time')


    super_lio_node = Node(
        package='super_lio',
        executable='super_lio_node',
        name='super_lio_node',
        output='screen',
        parameters=[
            lio_config,
            {'use_sim_time': ParameterValue(use_sim_time, value_type=bool)},
            {
                'lio.map.save_map_dir': ParameterValue(
                    map_save_directory, value_type=str)
            },
        ],
        arguments=['--ros-args', '--log-level', 'info']
    )

    pcl2scan_node = Node(
        package='pointcloud_to_laserscan',
        executable='pointcloud_to_laserscan_node',
        name='pointcloud_to_laserscan',
        output='screen',
        parameters=[{
            'target_frame': 'lidar_link',
            'transform_tolerance': 2.0,
            'min_height': -0.15,
            'max_height': 0.3,
            'angle_min': -3.14159,
            'angle_max': 3.14159,
            'angle_increment': 0.0087,
            'scan_time': 0.1,
            'range_min': 0.5,
            'range_max': 20.0,
            'use_inf': True,
            'concurrency_level': 1,
            'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
        }],
        remappings=[
            ('cloud_in', '/LIDAR/POINTS_NX'),
            ('scan', '/scan'),
        ],
        arguments=['--ros-args', '--log-level', 'warn']
    )

    slam_toolbox_node = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[
            slam_config,
            {'use_sim_time': ParameterValue(use_sim_time, value_type=bool)},
        ],
        arguments=['--ros-args', '--log-level', 'info']
    )

    rviz2_node = Node(
        package='rviz2',
        executable='rviz2',
        name='super_lio',
        arguments=['-d', rviz_config_file],
        parameters=[{'use_sim_time': ParameterValue(use_sim_time, value_type=bool)}],
        condition=IfCondition(rviz_flag)
    )

    save_map_script = os.path.join(get_package_prefix('super_lio'), 'lib', 'super_lio', 'save_2d_map.py')
    save_map_cmd = ExecuteProcess(
        cmd=['python3', save_map_script, '-f', grid_map_path],
        output='screen',
        name='save_map'
    )

    save_map_event = RegisterEventHandler(
        OnProcessExit(
            target_action=slam_toolbox_node,
            on_exit=[
                LogInfo(msg='SLAM node exited, saving 2D map...'),
                save_map_cmd
            ]
        )
    )

    delayed_slam = TimerAction(
        period=5.0,
        actions=[slam_toolbox_node],
    )

    ld = LaunchDescription()
    ld.add_action(declare_rviz_arg)
    ld.add_action(declare_sim_time_arg)
    ld.add_action(DeclareLaunchArgument(
        'map_save_directory', default_value='map'))
    ld.add_action(DeclareLaunchArgument(
        'grid_map_path', default_value=default_map_save_path))
    ld.add_action(super_lio_node)
    ld.add_action(pcl2scan_node)
    ld.add_action(delayed_slam)
    ld.add_action(rviz2_node)
    ld.add_action(save_map_event)

    return ld
