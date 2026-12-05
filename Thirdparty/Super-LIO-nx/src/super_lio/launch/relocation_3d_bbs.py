import os

from ament_index_python.packages import (
    get_package_prefix,
    get_package_share_directory,
)
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    super_lio_prefix = get_package_prefix('super_lio')
    super_lio_share = get_package_share_directory('super_lio')
    bbs_share = get_package_share_directory('ros2_test_rviz2')
    super_lio_workspace = os.path.dirname(os.path.dirname(super_lio_prefix))
    relocation_map_dir = os.path.join(
        os.path.dirname(super_lio_workspace), 'map_relocation')

    super_lio_config = os.path.join(
        super_lio_share, 'config', 'relocation.yaml')
    bbs_config = os.path.join(bbs_share, 'config', 'ros2_test.yaml')
    rviz_config = os.path.join(super_lio_share, 'rviz', 'relocation.rviz')

    map_path = LaunchConfiguration('map_path')
    map_yaml = LaunchConfiguration('map_yaml')
    expand_finest_level_neighbors = LaunchConfiguration(
        'expand_finest_level_neighbors')
    strict_warm_start = LaunchConfiguration('strict_warm_start')
    bbs_lidar_topic = LaunchConfiguration('bbs_lidar_topic')
    coarse_guess_topic = LaunchConfiguration('coarse_guess_topic')
    use_sim_time = LaunchConfiguration('use_sim_time')
    rviz = LaunchConfiguration('rviz')
    max_auto_attempts = LaunchConfiguration('max_auto_attempts')
    auto_imu_max_time_diff_sec = LaunchConfiguration(
        'auto_imu_max_time_diff_sec')
    coarse_guess_max_age_sec = LaunchConfiguration(
        'coarse_guess_max_age_sec')
    verification_timeout_sec = LaunchConfiguration(
        'verification_timeout_sec')

    bbs_node = Node(
        package='ros2_test_rviz2',
        executable='gpu_ros2_test_rviz2',
        name='gpu_ros2_test_rviz2',
        output='screen',
        parameters=[
            {'config': bbs_config},
            {'target_clouds': map_path},
            {
                'expand_finest_level_neighbors': ParameterValue(
                    expand_finest_level_neighbors, value_type=bool)
            },
            {
                'strict_warm_start': ParameterValue(
                    strict_warm_start, value_type=bool)
            },
            {'auto_mode': True},
            {'use_sim_time': ParameterValue(use_sim_time, value_type=bool)},
            {
                'max_auto_attempts': ParameterValue(
                    max_auto_attempts, value_type=int)
            },
            {
                'auto_imu_max_time_diff_sec': ParameterValue(
                    auto_imu_max_time_diff_sec, value_type=float)
            },
            {
                'verification_timeout_sec': ParameterValue(
                    verification_timeout_sec, value_type=float)
            },
        ],
        remappings=[
            ('/LIDAR/POINTS', bbs_lidar_topic),
            ('/global_pose', coarse_guess_topic),
        ],
    )

    super_lio_node = Node(
        package='super_lio',
        executable='relocation_node',
        name='relocation_node',
        output='screen',
        parameters=[
            super_lio_config,
            {'lio.map.map_path': map_path},
            {'lio.relocation.wait_for_coarse_guess': True},
            {'use_sim_time': ParameterValue(use_sim_time, value_type=bool)},
            {'lio.relocation.coarse_guess_topic': coarse_guess_topic},
            {
                'lio.relocation.coarse_guess_max_age_sec': ParameterValue(
                    coarse_guess_max_age_sec, value_type=float)
            },
        ],
        arguments=['--ros-args', '--log-level', 'info'],
    )

    map_to_odom_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_to_odom',
        arguments=[
            '--x', '0', '--y', '0', '--z', '0',
            '--roll', '0', '--pitch', '0', '--yaw', '0',
            '--frame-id', 'map', '--child-frame-id', 'odom',
        ],
        parameters=[
            {'use_sim_time': ParameterValue(use_sim_time, value_type=bool)},
        ],
        output='screen',
    )

    static_map_node = Node(
        package='super_lio',
        executable='static_map_publisher.py',
        name='static_map_publisher',
        output='screen',
        parameters=[{
            'yaml_filename': map_yaml,
            'frame_id': 'map',
            'topic_name': '/map',
            'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
        }],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='relocation_rviz',
        arguments=['-d', rviz_config],
        parameters=[
            {'use_sim_time': ParameterValue(use_sim_time, value_type=bool)},
        ],
        condition=IfCondition(rviz),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'map_path',
            default_value=os.path.join(relocation_map_dir, 'static_map.pcd'),
            description='Authoritative PCD loaded by both localization nodes',
        ),
        DeclareLaunchArgument(
            'map_yaml',
            default_value=os.path.join(relocation_map_dir, '2d_grid.yaml'),
            description='Occupancy grid YAML published on /map',
        ),
        DeclareLaunchArgument(
            'expand_finest_level_neighbors',
            default_value='false',
            description='Use only occupied voxels for final level-0 scoring',
        ),
        DeclareLaunchArgument(
            'strict_warm_start',
            default_value='true',
            description=(
                'Use expanded proposals but only strict level-0 scores for '
                'pruning and final localization'),
        ),
        DeclareLaunchArgument(
            'bbs_lidar_topic',
            default_value='/LIDAR/POINTS_NX',
            description='Live LiDAR topic consumed by 3D-BBS',
        ),
        DeclareLaunchArgument(
            'coarse_guess_topic',
            default_value='/lio/relocation/coarse_guess',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use ROS system time for live robot sensors',
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='true',
            description='Start RViz with relocation overlays',
        ),
        DeclareLaunchArgument(
            'max_auto_attempts',
            default_value='3',
        ),
        DeclareLaunchArgument(
            'auto_imu_max_time_diff_sec',
            default_value='0.1',
            description='Maximum point-cloud/IMU stamp delta for automatic BBS',
        ),
        DeclareLaunchArgument(
            'coarse_guess_max_age_sec',
            default_value='15.0',
            description='Source-scan age window including BBS compute time',
        ),
        DeclareLaunchArgument(
            'verification_timeout_sec',
            default_value='5.0',
            description='Maximum wait for Super-LIO initialization acknowledgement',
        ),
        LogInfo(msg=[
            'Using one authoritative map for 3d_bbs and Super-LIO: ',
            map_path,
        ]),
        map_to_odom_tf,
        static_map_node,
        super_lio_node,
        TimerAction(period=1.0, actions=[bbs_node]),
        rviz_node,
    ])
