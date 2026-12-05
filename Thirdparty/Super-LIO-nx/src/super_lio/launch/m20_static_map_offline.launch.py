import os

from ament_index_python.packages import (
    get_package_prefix,
    get_package_share_directory,
)
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    super_lio_prefix = get_package_prefix('super_lio')
    super_lio_workspace = os.path.dirname(os.path.dirname(super_lio_prefix))
    static_map_dir = os.path.join(
        super_lio_workspace, 'src', 'super_lio', 'map_static')
    super_lio_share = get_package_share_directory('super_lio')
    m_detector_share = get_package_share_directory('m_detector')

    bag_path = LaunchConfiguration('bag_path')
    output_path = LaunchConfiguration('output_path')

    return LaunchDescription([
        DeclareLaunchArgument(
            'bag_path',
            description='Input rosbag2 directory',
        ),
        DeclareLaunchArgument(
            'output_path',
            default_value=os.path.join(static_map_dir, 'static_map.pcd'),
            description='Output filtered PCD path',
        ),
        Node(
            package='m_detector',
            executable='super_lio_static_offline',
            name='super_lio_static_offline',
            output='screen',
            arguments=['--bag', bag_path, '--output', output_path],
            parameters=[
                os.path.join(super_lio_share, 'config', 'lidar_points.yaml'),
                os.path.join(m_detector_share, 'config', 'm20_static_map.yaml'),
                {'lio.map.save_map': False},
            ],
        ),
    ])
