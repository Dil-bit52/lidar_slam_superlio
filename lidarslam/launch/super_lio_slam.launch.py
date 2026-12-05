"""Launch Super-LIO online node with graph_based_slam loop closure."""

# Copyright 2026 Sasaki
# All rights reserved.
#
# Software License Agreement (BSD 2-Clause Simplified License)
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
#  * Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
#  * Redistributions in binary form must reproduce the above
#    copyright notice, this list of conditions and the following
#    disclaimer in the documentation and/or other materials provided
#    with the distribution.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
# LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
import yaml


def _parse_bool_arg(value):
    """Parse a launch boolean override."""
    return value.strip().lower() in ('true', '1', 'yes', 'on')


def _parse_float_list_arg(value):
    """Parse a comma- or YAML-bracketed list of floats."""
    parsed = yaml.safe_load(value)
    if isinstance(parsed, (list, tuple)):
        return [float(v) for v in parsed]
    return [float(tok.strip()) for tok in value.split(',') if tok.strip()]


def _add_optional_param_override(overrides, context, arg_name, parser, param_name=None):
    """Append an override only when the launch argument is explicitly set."""
    value = LaunchConfiguration(arg_name).perform(context)
    if value == '':
        return
    overrides[param_name or arg_name] = parser(value)


def _matmul3(a, b):
    """Multiply two 3x3 row-major matrices."""
    return [
        [
            a[r][0] * b[0][c] + a[r][1] * b[1][c] + a[r][2] * b[2][c]
            for c in range(3)
        ]
        for r in range(3)
    ]


def _matvec3(mat, vec):
    """Multiply a 3x3 row-major matrix by a 3-vector."""
    return [
        mat[r][0] * vec[0] + mat[r][1] * vec[1] + mat[r][2] * vec[2]
        for r in range(3)
    ]


def _euler_xyz_deg_to_matrix(roll_deg, pitch_deg, yaw_deg):
    """Compute R = Rz(yaw) * Ry(pitch) * Rx(roll) matching Super-LIO odom_robo."""
    rx = math.radians(roll_deg)
    ry = math.radians(pitch_deg)
    rz = math.radians(yaw_deg)
    cx, sx = math.cos(rx), math.sin(rx)
    cy, sy = math.cos(ry), math.sin(ry)
    cz, sz = math.cos(rz), math.sin(rz)
    return [
        [cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx],
        [sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx],
        [-sy, cy * sx, cy * cx],
    ]


def _rot_matrix_to_quat_xyzw(mat):
    """Convert a 3x3 rotation matrix to a normalized quaternion [qx, qy, qz, qw]."""
    trace = mat[0][0] + mat[1][1] + mat[2][2]
    if trace > 0.0:
        s = 2.0 * math.sqrt(trace + 1.0)
        qw = 0.25 * s
        qx = (mat[2][1] - mat[1][2]) / s
        qy = (mat[0][2] - mat[2][0]) / s
        qz = (mat[1][0] - mat[0][1]) / s
    elif mat[0][0] > mat[1][1] and mat[0][0] > mat[2][2]:
        s = 2.0 * math.sqrt(1.0 + mat[0][0] - mat[1][1] - mat[2][2])
        qw = (mat[2][1] - mat[1][2]) / s
        qx = 0.25 * s
        qy = (mat[0][1] + mat[1][0]) / s
        qz = (mat[0][2] + mat[2][0]) / s
    elif mat[1][1] > mat[2][2]:
        s = 2.0 * math.sqrt(1.0 + mat[1][1] - mat[0][0] - mat[2][2])
        qw = (mat[0][2] - mat[2][0]) / s
        qx = (mat[0][1] + mat[1][0]) / s
        qy = 0.25 * s
        qz = (mat[1][2] + mat[2][1]) / s
    else:
        s = 2.0 * math.sqrt(1.0 + mat[2][2] - mat[0][0] - mat[1][1])
        qw = (mat[1][0] - mat[0][1]) / s
        qx = (mat[0][2] + mat[2][0]) / s
        qy = (mat[1][2] + mat[2][1]) / s
        qz = 0.25 * s
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm <= 0.0:
        return [0.0, 0.0, 0.0, 1.0]
    return [qx / norm, qy / norm, qz / norm, qw / norm]


def load_super_lio_params(path):
    """Read a Super-LIO parameter YAML, flat or in the ros__parameters layout."""
    with open(path, encoding='utf-8') as stream:
        data = yaml.safe_load(stream) or {}
    for value in data.values():
        if isinstance(value, dict) and 'ros__parameters' in value:
            return dict(value['ros__parameters'])
    return dict(data)


def derive_lidar2base_from_super_lio_yaml(path):
    """Derive extrinsic_lidar2base_quat_xyzw_xyz (T_B_L = T_B_I * T_I_L) from Super-LIO YAML."""
    params = load_super_lio_params(path)
    lidar_imu = params.get('lio.extrinsic.lidar_imu')
    odom_robo = params.get('lio.extrinsic.odom_robo')
    if lidar_imu is None or odom_robo is None:
        return None
    if len(lidar_imu) != 12 or len(odom_robo) != 6:
        raise ValueError(
            'Expected lio.extrinsic.lidar_imu (12 values) and '
            'lio.extrinsic.odom_robo (6 values)'
        )

    # lidar_imu stores [tx, ty, tz] followed by column-major 3x3 R_I_L.
    t_i_l = [float(lidar_imu[0]), float(lidar_imu[1]), float(lidar_imu[2])]
    r_i_l = [
        [float(lidar_imu[3]), float(lidar_imu[6]), float(lidar_imu[9])],
        [float(lidar_imu[4]), float(lidar_imu[7]), float(lidar_imu[10])],
        [float(lidar_imu[5]), float(lidar_imu[8]), float(lidar_imu[11])],
    ]

    # odom_robo stores [tx, ty, tz, roll_deg, pitch_deg, yaw_deg] for T_B_I.
    t_b_i = [float(odom_robo[0]), float(odom_robo[1]), float(odom_robo[2])]
    r_b_i = _euler_xyz_deg_to_matrix(
        float(odom_robo[3]), float(odom_robo[4]), float(odom_robo[5])
    )

    r_b_l = _matmul3(r_b_i, r_i_l)
    rotated = _matvec3(r_b_i, t_i_l)
    t_b_l = [rotated[i] + t_b_i[i] for i in range(3)]
    q_b_l = _rot_matrix_to_quat_xyzw(r_b_l)
    return q_b_l + t_b_l


def create_super_lio_node(context, *args, **kwargs):
    """Create the Super-LIO online frontend node with safe integration defaults."""
    del args
    del kwargs

    deskewed_scan_topic = LaunchConfiguration('deskewed_scan_topic').perform(context)
    odom_topic = LaunchConfiguration('odom_topic').perform(context)

    parameters = [
        {
            'use_sim_time': _parse_bool_arg(
                LaunchConfiguration('use_sim_time').perform(context)
            ),
            'lio.ros.publish_tf': False,
            'lio.ros.output_queue_depth': 128,
            'lio.output.publish_high_rate_odom': False,
            'lio.output.deskewed_scan_topic': deskewed_scan_topic,
        }
    ]

    super_lio_param_file = LaunchConfiguration('super_lio_param_file').perform(context)
    if super_lio_param_file:
        parameters.append(super_lio_param_file)

    overrides = {}
    _add_optional_param_override(overrides, context, 'lidar_topic', str, 'lio.ros.lidar_topic')
    _add_optional_param_override(overrides, context, 'imu_topic', str, 'lio.ros.imu_topic')
    _add_optional_param_override(overrides, context, 'base_frame', str, 'lio.ros.body_frame')
    _add_optional_param_override(overrides, context, 'odom_frame', str, 'lio.ros.odom_frame')
    _add_optional_param_override(overrides, context, 'lidar_frame', str, 'lio.ros.lidar_frame')
    _add_optional_param_override(
        overrides, context, 'lidar_reliable', _parse_bool_arg, 'lio.ros.lidar_reliable'
    )
    _add_optional_param_override(
        overrides, context, 'imu_reliable', _parse_bool_arg, 'lio.ros.imu_reliable'
    )
    _add_optional_param_override(
        overrides, context, 'publish_tf', _parse_bool_arg, 'lio.ros.publish_tf'
    )
    _add_optional_param_override(
        overrides, context, 'publish_high_rate_odom', _parse_bool_arg,
        'lio.output.publish_high_rate_odom',
    )
    _add_optional_param_override(
        overrides, context, 'output_queue_depth', int, 'lio.ros.output_queue_depth'
    )
    _add_optional_param_override(
        overrides, context, 'tbb_threads', int, 'lio.runtime.tbb_threads'
    )
    if deskewed_scan_topic:
        overrides['lio.output.deskewed_scan_topic'] = deskewed_scan_topic
    if overrides:
        parameters.append(overrides)

    remappings = []
    if odom_topic and odom_topic != '/lio/odom_lidar':
        remappings.append(('/lio/odom_lidar', odom_topic))

    return [
        Node(
            package='super_lio',
            executable='super_lio_node',
            name='super_lio',
            parameters=parameters,
            remappings=remappings,
            output='screen',
            emulate_tty=True,
        ),
    ]


def create_graph_based_slam_node(context, *args, **kwargs):
    """Create graph_based_slam subscribing to Super-LIO deskewed scans and odometry."""
    del args
    del kwargs

    deskewed_scan_topic = LaunchConfiguration('deskewed_scan_topic').perform(context)
    odom_topic = LaunchConfiguration('odom_topic').perform(context)

    parameters = [
        LaunchConfiguration('main_param_dir'),
        {
            'global_frame_id': LaunchConfiguration('global_frame_id'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'use_odom_input': True,
            'gnss_topic': LaunchConfiguration('gnss_topic'),
            'map_save_dir': LaunchConfiguration('save_dir'),
            'save_pose_graph_path': PathJoinSubstitution([
                LaunchConfiguration('save_dir'),
                'pose_graph.g2o',
            ]),
            'save_map_path': PathJoinSubstitution([
                LaunchConfiguration('save_dir'),
                'map.pcd',
            ]),
        },
    ]

    overrides = {}
    _add_optional_param_override(
        overrides, context, 'adjacent_edge_info_weight', float,
    )
    _add_optional_param_override(
        overrides, context, 'use_scan_context', _parse_bool_arg,
    )
    _add_optional_param_override(
        overrides, context, 'use_pcd_cache', _parse_bool_arg,
    )
    _add_optional_param_override(
        overrides, context, 'threshold_loop_closure_score', float,
    )
    _add_optional_param_override(
        overrides, context, 'distance_loop_closure', float,
    )
    _add_optional_param_override(
        overrides, context, 'odom_cloud_sync_queue_size', int,
    )
    _add_optional_param_override(
        overrides, context, 'odom_cloud_sync_use_exact_time', _parse_bool_arg,
    )
    _add_optional_param_override(
        overrides, context, 'cloud_subscriber_qos_reliable', _parse_bool_arg,
    )

    explicit_extrinsic = LaunchConfiguration(
        'extrinsic_lidar2base_quat_xyzw_xyz'
    ).perform(context)
    if explicit_extrinsic:
        values = _parse_float_list_arg(explicit_extrinsic)
        if len(values) != 7:
            raise ValueError(
                'extrinsic_lidar2base_quat_xyzw_xyz must contain 7 values '
                '[qx, qy, qz, qw, x, y, z]'
            )
        overrides['extrinsic_lidar2base_quat_xyzw_xyz'] = values
    else:
        super_lio_param_file = LaunchConfiguration('super_lio_param_file').perform(context)
        if super_lio_param_file:
            derived = derive_lidar2base_from_super_lio_yaml(super_lio_param_file)
            if derived is not None:
                overrides['extrinsic_lidar2base_quat_xyzw_xyz'] = derived

    if os.environ.get('LIDARSLAM_BENCHMARK_NO_MAP_ARTIFACTS') == '1':
        overrides['use_save_map_in_loop'] = False
        overrides['save_pose_graph_path'] = ''
    if overrides:
        parameters.append(overrides)

    return [
        Node(
            package='graph_based_slam',
            executable='graph_based_slam_node',
            parameters=parameters,
            remappings=[
                ('odom_input', odom_topic),
                ('cloud_input', deskewed_scan_topic),
            ],
            output='screen',
        ),
    ]


def generate_launch_description():
    """Create the combined Super-LIO + graph_based_slam launch description."""
    pkg_share = get_package_share_directory('lidarslam')
    main_param_dir_default = os.path.join(pkg_share, 'param', 'lidarslam.yaml')
    rviz_config_default = os.path.join(pkg_share, 'rviz', 'mapping.rviz')

    return LaunchDescription([
        DeclareLaunchArgument(
            'main_param_dir',
            default_value=main_param_dir_default,
            description=(
                'Full path to the lidarslam parameter YAML '
                '(graph_based_slam section).'
            ),
        ),
        DeclareLaunchArgument(
            'super_lio_param_file',
            default_value='',
            description=(
                'Full path to the Super-LIO parameter YAML '
                '(sensor type, extrinsics, filtering, initialization).'
            ),
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation time (/clock).',
        ),
        DeclareLaunchArgument(
            'global_frame_id',
            default_value='map',
            description='Global frame id.',
        ),
        DeclareLaunchArgument(
            'save_dir',
            default_value='.',
            description='Directory for graph_based_slam outputs (pose_graph.g2o / map.pcd).',
        ),
        DeclareLaunchArgument(
            'odom_topic',
            default_value='/lio/odom_lidar',
            description='Scan-end odometry topic published by Super-LIO and consumed by backend.',
        ),
        DeclareLaunchArgument(
            'deskewed_scan_topic',
            default_value='/super_lio/deskewed_scan',
            description='Deskewed LiDAR-frame scan topic published by Super-LIO.',
        ),
        DeclareLaunchArgument(
            'gnss_topic',
            default_value='/gnss/fix',
            description='NavSatFix topic for graph_based_slam when use_gnss:=true.',
        ),
        DeclareLaunchArgument(
            'lidar_topic',
            default_value='',
            description='Optional override for lio.ros.lidar_topic.',
        ),
        DeclareLaunchArgument(
            'imu_topic',
            default_value='',
            description='Optional override for lio.ros.imu_topic.',
        ),
        DeclareLaunchArgument(
            'base_frame',
            default_value='',
            description='Optional override for lio.ros.body_frame.',
        ),
        DeclareLaunchArgument(
            'odom_frame',
            default_value='',
            description='Optional override for lio.ros.odom_frame.',
        ),
        DeclareLaunchArgument(
            'lidar_frame',
            default_value='',
            description='Optional override for lio.ros.lidar_frame.',
        ),
        DeclareLaunchArgument(
            'lidar_reliable',
            default_value='',
            description='Optional override for lio.ros.lidar_reliable.',
        ),
        DeclareLaunchArgument(
            'imu_reliable',
            default_value='',
            description='Optional override for lio.ros.imu_reliable.',
        ),
        DeclareLaunchArgument(
            'publish_tf',
            default_value='',
            description='Optional override for lio.ros.publish_tf (default false in launch).',
        ),
        DeclareLaunchArgument(
            'publish_high_rate_odom',
            default_value='',
            description='Optional override for lio.output.publish_high_rate_odom.',
        ),
        DeclareLaunchArgument(
            'output_queue_depth',
            default_value='',
            description='Optional override for lio.ros.output_queue_depth (default 128).',
        ),
        DeclareLaunchArgument(
            'tbb_threads',
            default_value='',
            description='Optional override for lio.runtime.tbb_threads.',
        ),
        DeclareLaunchArgument(
            'extrinsic_lidar2base_quat_xyzw_xyz',
            default_value='',
            description=(
                'Optional explicit 7-value [qx, qy, qz, qw, x, y, z] LiDAR-to-base extrinsic '
                'for graph_based_slam (derived automatically from super_lio_param_file if empty).'
            ),
        ),
        DeclareLaunchArgument(
            'odom_cloud_sync_queue_size',
            default_value='',
            description='Optional override for graph_based_slam odom_cloud_sync_queue_size.',
        ),
        DeclareLaunchArgument(
            'odom_cloud_sync_use_exact_time',
            default_value='',
            description='Optional override for graph_based_slam odom_cloud_sync_use_exact_time.',
        ),
        DeclareLaunchArgument(
            'cloud_subscriber_qos_reliable',
            default_value='',
            description='Optional override for graph_based_slam cloud_subscriber_qos_reliable.',
        ),
        DeclareLaunchArgument(
            'adjacent_edge_info_weight',
            default_value='',
            description='Optional override for adjacent_edge_info_weight.',
        ),
        DeclareLaunchArgument(
            'use_scan_context',
            default_value='',
            description='Optional override for use_scan_context.',
        ),
        DeclareLaunchArgument(
            'use_pcd_cache',
            default_value='',
            description='Optional override for use_pcd_cache.',
        ),
        DeclareLaunchArgument(
            'threshold_loop_closure_score',
            default_value='',
            description='Optional override for threshold_loop_closure_score.',
        ),
        DeclareLaunchArgument(
            'distance_loop_closure',
            default_value='',
            description='Optional override for distance_loop_closure.',
        ),
        DeclareLaunchArgument(
            'publish_static_tf',
            default_value='false',
            description='Publish an optional static TF between two configurable frames.',
        ),
        DeclareLaunchArgument(
            'static_tf_parent',
            default_value='base_link',
            description='Parent frame for the optional static TF.',
        ),
        DeclareLaunchArgument(
            'static_tf_child',
            default_value='lidar',
            description='Child frame for the optional static TF.',
        ),
        DeclareLaunchArgument('static_tf_x', default_value='0.0'),
        DeclareLaunchArgument('static_tf_y', default_value='0.0'),
        DeclareLaunchArgument('static_tf_z', default_value='0.0'),
        DeclareLaunchArgument('static_tf_qx', default_value='0.0'),
        DeclareLaunchArgument('static_tf_qy', default_value='0.0'),
        DeclareLaunchArgument('static_tf_qz', default_value='0.0'),
        DeclareLaunchArgument('static_tf_qw', default_value='1.0'),
        DeclareLaunchArgument(
            'use_rviz',
            default_value='false',
            description='Start RViz.',
        ),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=rviz_config_default,
            description='Full path to the RViz config file.',
        ),
        OpaqueFunction(function=create_super_lio_node),
        OpaqueFunction(function=create_graph_based_slam_node),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=[
                LaunchConfiguration('static_tf_x'),
                LaunchConfiguration('static_tf_y'),
                LaunchConfiguration('static_tf_z'),
                LaunchConfiguration('static_tf_qx'),
                LaunchConfiguration('static_tf_qy'),
                LaunchConfiguration('static_tf_qz'),
                LaunchConfiguration('static_tf_qw'),
                LaunchConfiguration('static_tf_parent'),
                LaunchConfiguration('static_tf_child'),
            ],
            condition=IfCondition(LaunchConfiguration('publish_static_tf')),
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
            arguments=['-d', LaunchConfiguration('rviz_config')],
            condition=IfCondition(LaunchConfiguration('use_rviz')),
            output='screen',
        ),
    ])
