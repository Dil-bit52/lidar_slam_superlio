from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    lio_config = PathJoinSubstitution(
        [FindPackageShare('super_lio'), 'config', 'lidar_points.yaml']
    )
    pgo_config = PathJoinSubstitution([FindPackageShare('pgo'), 'config', 'pgo.yaml'])
    rviz_config = PathJoinSubstitution([FindPackageShare('pgo'), 'rviz', 'pgo.rviz'])

    use_sim_time = LaunchConfiguration('use_sim_time')
    rviz = LaunchConfiguration('rviz')
    super_lio_save_directory = LaunchConfiguration(
        'super_lio_save_directory')
    pgo_save_directory = LaunchConfiguration('pgo_save_directory')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument(
            'super_lio_save_directory',
            default_value='map_pgo/latest'),
        DeclareLaunchArgument(
            'pgo_save_directory',
            default_value='/tmp/super_lio_pgo'),
        Node(
            package='super_lio',
            executable='super_lio_node',
            name='super_lio_node',
            output='screen',
            parameters=[
                lio_config,
                {
                    'lio.ros.odom_frame': 'odom',
                    'lio.ros.body_frame': 'base_link_dog',
                    'lio.map.save_map': True,
                    'lio.map.merge_fragments': False,
                    'lio.map.save_map_dir': ParameterValue(
                        super_lio_save_directory, value_type=str),
                    'lio.extrinsic.odom_robo': [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                    'lio.output.map': True,
                    'lio.output.dense': False,
                    'lio.output.pub_step': 3,
                    'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
                },
            ],
        ),
        Node(
            package='pgo',
            executable='pgo_node',
            name='pgo_node',
            output='screen',
            parameters=[
                {'config_path': pgo_config},
                {'save_directory': ParameterValue(
                    pgo_save_directory, value_type=str)},
                {'use_sim_time': ParameterValue(use_sim_time, value_type=bool)},
            ],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='super_lio_pgo_rviz',
            output='screen',
            arguments=['-d', rviz_config],
            parameters=[{'use_sim_time': ParameterValue(use_sim_time, value_type=bool)}],
            condition=IfCondition(rviz),
        ),
    ])
