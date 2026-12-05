from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config_path = PathJoinSubstitution([FindPackageShare('pgo'), 'config', 'pgo.yaml'])
    rviz_path = PathJoinSubstitution([FindPackageShare('pgo'), 'rviz', 'pgo.rviz'])

    use_sim_time = LaunchConfiguration('use_sim_time')
    rviz = LaunchConfiguration('rviz')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        Node(
            package='pgo',
            executable='pgo_node',
            name='pgo_node',
            output='screen',
            parameters=[
                {'config_path': config_path},
                {'use_sim_time': ParameterValue(use_sim_time, value_type=bool)},
            ],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='pgo_rviz',
            output='screen',
            arguments=['-d', rviz_path],
            parameters=[{'use_sim_time': ParameterValue(use_sim_time, value_type=bool)}],
            condition=IfCondition(rviz),
        ),
    ])
