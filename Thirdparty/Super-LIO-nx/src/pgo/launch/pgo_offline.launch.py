from datetime import datetime
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def launch_offline(context):
    bag_path = LaunchConfiguration('bag_path').perform(context)
    output_root = Path(
        LaunchConfiguration('output_directory').perform(context)
    ).expanduser().resolve()
    session_directory = output_root / datetime.now().strftime('%Y%m%d_%H%M%S')
    imu_topic = LaunchConfiguration('imu_topic').perform(context)
    lidar_topic = LaunchConfiguration('lidar_topic').perform(context)
    loop_search_radius = LaunchConfiguration(
        'loop_search_radius').perform(context)
    loop_search_xy_only = LaunchConfiguration(
        'loop_search_xy_only').perform(context)
    loop_debug = LaunchConfiguration('loop_debug').perform(context)
    forced_loop_target = LaunchConfiguration(
        'forced_loop_target').perform(context)
    forced_loop_source = LaunchConfiguration(
        'forced_loop_source').perform(context)
    forced_loop_only = LaunchConfiguration(
        'forced_loop_only').perform(context)
    evaluate_all_candidates = LaunchConfiguration(
        'evaluate_all_candidates').perform(context)
    lio_config = PathJoinSubstitution(
        [FindPackageShare('super_lio'), 'config', 'lidar_points.yaml']
    ).perform(context)
    pgo_config = PathJoinSubstitution(
        [FindPackageShare('pgo'), 'config', 'pgo.yaml']
    ).perform(context)

    return [
        LogInfo(msg=f'PGO offline output directory: {session_directory}'),
        Node(
            package='pgo',
            executable='pgo_offline_bag',
            name='pgo_offline_bag',
            output='screen',
            arguments=[
                '--bag', bag_path,
                '--output', str(session_directory),
                '--config', pgo_config,
                '--imu-topic', imu_topic,
                '--lidar-topic', lidar_topic,
                '--loop-search-radius', loop_search_radius,
                '--loop-search-xy-only', loop_search_xy_only,
                '--loop-debug', loop_debug,
                '--forced-loop-target', forced_loop_target,
                '--forced-loop-source', forced_loop_source,
                '--forced-loop-only', forced_loop_only,
                '--evaluate-all-candidates', evaluate_all_candidates,
            ],
            parameters=[
                lio_config,
                {
                    'lio.map.save_map': False,
                    'lio.output.map': False,
                    'lio.eva.timer': False,
                    'lio.extrinsic.odom_robo': [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                    'use_sim_time': False,
                },
            ],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'bag_path',
            description='Input rosbag2 directory',
        ),
        DeclareLaunchArgument(
            'output_directory',
            default_value='/tmp/super_lio_pgo_offline',
            description='Root directory for timestamped offline PGO sessions',
        ),
        DeclareLaunchArgument('imu_topic', default_value='/IMU'),
        DeclareLaunchArgument('lidar_topic', default_value='/LIDAR/POINTS'),
        DeclareLaunchArgument('loop_search_radius', default_value='-1.0'),
        DeclareLaunchArgument('loop_search_xy_only', default_value='false'),
        DeclareLaunchArgument('loop_debug', default_value='false'),
        DeclareLaunchArgument('forced_loop_target', default_value='-1'),
        DeclareLaunchArgument('forced_loop_source', default_value='-1'),
        DeclareLaunchArgument('forced_loop_only', default_value='false'),
        DeclareLaunchArgument(
            'evaluate_all_candidates', default_value='false'),
        OpaqueFunction(function=launch_offline),
    ])
