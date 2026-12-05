"""Map construction_maze with the Portal roof Helios and front-left IMU."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package = FindPackageShare("super_lio")
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument(
            "config",
            default_value=PathJoinSubstitution([
                package, "config", "construction_maze_portal_mapping.yaml",
            ]),
        ),
        Node(
            package="super_lio", executable="super_lio_node", name="super_lio_mapping",
            parameters=[LaunchConfiguration("config")], output="screen",
        ),
        Node(
            package="rviz2", executable="rviz2", name="super_lio_mapping_rviz",
            arguments=[
                "-d", PathJoinSubstitution([package, "rviz", "lio.rviz"]),
                "-f", "map",
            ],
            parameters=[{"use_sim_time": True}],
            condition=IfCondition(LaunchConfiguration("rviz")),
        ),
    ])
