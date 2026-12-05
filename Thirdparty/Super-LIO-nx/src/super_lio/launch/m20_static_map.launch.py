from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, LogInfo, RegisterEventHandler, TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import os


def generate_launch_description():
    m_detector_config = os.path.join(
        get_package_share_directory('m_detector'), 'config', 'm20_static_map.yaml')
    super_lio_prefix = get_package_prefix('super_lio')
    super_lio_workspace = os.path.dirname(os.path.dirname(super_lio_prefix))
    static_map_dir = os.path.join(
        super_lio_workspace, 'src', 'super_lio', 'map_static')
    super_lio_share = get_package_share_directory('super_lio')
    super_lio_config = os.path.join(super_lio_share, 'config', 'lidar_points.yaml')
    slam_config = os.path.join(super_lio_share, 'config', 'slam_toolbox.yaml')
    rviz_config = os.path.join(super_lio_share, 'rviz', 'lio.rviz')
    output_path = LaunchConfiguration('output_path')
    grid_map_path = LaunchConfiguration('grid_map_path')
    map_save_directory = LaunchConfiguration('map_save_directory')
    save_map_script = os.path.join(
        get_package_prefix('super_lio'), 'lib', 'super_lio', 'save_2d_map.py')
    use_rviz = LaunchConfiguration('use_rviz')
    use_grid_map = LaunchConfiguration('use_grid_map')

    slam_toolbox = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[slam_config],
        condition=IfCondition(use_grid_map),
    )

    save_grid_map = ExecuteProcess(
        cmd=['python3', save_map_script, '-f', grid_map_path],
        output='screen',
    )
    save_grid_map_event = RegisterEventHandler(
        OnProcessExit(
            target_action=slam_toolbox,
            on_exit=[LogInfo(msg='SLAM node exited, saving static 2D map...'), save_grid_map],
        )
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument(
            'output_path',
            default_value=os.path.join(static_map_dir, 'static_map.pcd'),
        ),
        DeclareLaunchArgument(
            'grid_map_path',
            default_value=os.path.join(static_map_dir, '2d_grid'),
        ),
        DeclareLaunchArgument('use_grid_map', default_value='true'),
        DeclareLaunchArgument(
            'map_save_directory', default_value='map_static'),
        Node(
            package='m_detector',
            executable='super_lio_static_offline',
            name='super_lio_static_map',
            output='screen',
            sigterm_timeout=['600'],
            sigkill_timeout=['600'],
            arguments=['--online', '--output', output_path],
            parameters=[
                super_lio_config,
                m_detector_config,
                {
                    'lio.ros.lidar_topic': '/LIDAR/POINTS_NX',
                    'lio.map.save_map': True,
                    'lio.map.merge_fragments': False,
                    'lio.map.save_map_dir': map_save_directory,
                },
            ],
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="static_tf_base2lidar",
            arguments=["0", "0", "0", "0", "0", "0", "base_link_dog", "lidar_link"],
        ),
        Node(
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
            }],
            remappings=[
                ('cloud_in', '/LIDAR/POINTS_NX'),
                ('scan', '/scan'),
            ],
            condition=IfCondition(use_grid_map),
        ),
        TimerAction(period=5.0, actions=[slam_toolbox]),
        save_grid_map_event,
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_config],
            condition=IfCondition(use_rviz),
        ),
    ])
