"""
task4_launch.py

Launches the full Task 4 navigation stack:
  1. scan_matching_skeleton (ICP localization) -- with /lidar remapped to /scan
  2. coverage_path_generator (boustrophedon planner)
  3. pure_pursuit_node (waypoint follower)

Usage:
  ros2 launch task4_navigation task4_launch.py

To override field corners or parameters:
  ros2 launch task4_navigation task4_launch.py \
      config_file:=/path/to/your/field_config.yaml
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    pkg_dir = get_package_share_directory('task4_navigation')
    default_config = os.path.join(pkg_dir, 'config', 'task4_field.yaml')

    config_file = LaunchConfiguration('config_file')

    declare_config = DeclareLaunchArgument(
        'config_file',
        default_value=default_config,
        description='Path to YAML config file with field corners and nav params'
    )

    # --- ICP Scan Matching (localization) ---
    # Remap /scan to /lidar since the Gazebo bridge publishes LiDAR on /lidar
    scan_matcher = Node(
        package='scan_matching_skeleton',
        executable='scan_matcher',
        name='scan_matcher',
        output='screen',
        remappings=[('/scan', '/lidar')],
    )

    # --- Coverage Path Generator ---
    coverage_gen = Node(
        package='task4_navigation',
        executable='coverage_path_generator.py',
        name='coverage_path_generator',
        output='screen',
        parameters=[config_file],
    )

    # --- Pure Pursuit Controller ---
    pure_pursuit = Node(
        package='task4_navigation',
        executable='pure_pursuit_node',
        name='pure_pursuit_node',
        output='screen',
        parameters=[config_file],
    )

    ld = LaunchDescription()
    ld.add_action(declare_config)
    ld.add_action(scan_matcher)
    ld.add_action(coverage_gen)
    ld.add_action(pure_pursuit)
    return ld
