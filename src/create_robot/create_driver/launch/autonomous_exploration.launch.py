#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Launch the complete physical-robot autonomous exploration stack."""
    arguments = [
        DeclareLaunchArgument('wheel_covariance_file', default_value=PathJoinSubstitution([
            FindPackageShare('generic_motor_driver'), 'config', 'wheel_odometry_covariance.yaml'])),
        DeclareLaunchArgument('use_relay', default_value='false'),
        DeclareLaunchArgument('use_d455', default_value='true'),
        DeclareLaunchArgument('use_d455_navigation', default_value='true'),
        DeclareLaunchArgument('use_d455_rgbd', default_value='false'),
        DeclareLaunchArgument('use_d455_imu', default_value='false'),
        DeclareLaunchArgument('d455_serial', default_value='_039222250294'),
        DeclareLaunchArgument('use_lidar', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('joy_dev', default_value='/dev/input/js0'),
        DeclareLaunchArgument('relay_dev', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('lidar_dev', default_value='/dev/lidar'),
        DeclareLaunchArgument('wall_clearance', default_value='1.0'),
        DeclareLaunchArgument('wall_speed', default_value='0.25'),
        DeclareLaunchArgument('wall_lost_timeout', default_value='10.0'),
        DeclareLaunchArgument('wall_heading_gain', default_value='1.25'),
        DeclareLaunchArgument('wall_distance_gain', default_value='0.85'),
        DeclareLaunchArgument('wall_turn_speed', default_value='0.30'),
        DeclareLaunchArgument('wall_front_stop_distance', default_value='0.45'),
        DeclareLaunchArgument('wall_emergency_clearance', default_value='0.15'),
        DeclareLaunchArgument('minimum_new_area', default_value='0.50'),
        DeclareLaunchArgument('frontier_forward_progress_weight', default_value='4.0'),
        DeclareLaunchArgument('frontier_forward_alignment_weight', default_value='12.0'),
        DeclareLaunchArgument('frontier_reverse_penalty', default_value='30.0'),
        DeclareLaunchArgument('expected_traversal_speed', default_value='0.12'),
        DeclareLaunchArgument('maximum_traversal_timeout', default_value='1800.0'),
    ]
    mapping = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('generic_motor_driver'),
                'launch',
                'complete_robot_mapping.launch.py',
            ])
        ),
        launch_arguments={
            'wheel_covariance_file': LaunchConfiguration('wheel_covariance_file'),
            'use_relay': LaunchConfiguration('use_relay'),
            'use_d455': LaunchConfiguration('use_d455'),
            'use_d455_navigation': LaunchConfiguration('use_d455_navigation'),
            'use_d455_rgbd': LaunchConfiguration('use_d455_rgbd'),
            'use_d455_imu': LaunchConfiguration('use_d455_imu'),
            'd455_serial': LaunchConfiguration('d455_serial'),
            'use_lidar': LaunchConfiguration('use_lidar'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'rviz': LaunchConfiguration('rviz'),
            'joy_dev': LaunchConfiguration('joy_dev'),
            'relay_dev': LaunchConfiguration('relay_dev'),
            'lidar_dev': LaunchConfiguration('lidar_dev'),
            'use_nav2': 'true',
            'use_opencv_mapping_driver': 'true',
            'opencv_mapping_initially_enabled': 'false',
            'opencv_mapping_wall_clearance': LaunchConfiguration('wall_clearance'),
            'opencv_mapping_speed': LaunchConfiguration('wall_speed'),
            'opencv_mapping_wall_lost_timeout': LaunchConfiguration(
                'wall_lost_timeout'
            ),
            'opencv_mapping_heading_gain': LaunchConfiguration('wall_heading_gain'),
            'opencv_mapping_distance_gain': LaunchConfiguration('wall_distance_gain'),
            'opencv_mapping_turn_speed': LaunchConfiguration('wall_turn_speed'),
            'opencv_mapping_front_stop_distance': LaunchConfiguration(
                'wall_front_stop_distance'
            ),
            'opencv_mapping_emergency_clearance': LaunchConfiguration(
                'wall_emergency_clearance'
            ),
            'opencv_mapping_crawl_speed': '0.12',
            'use_mapping_progress_monitor': 'true',
            'mapping_min_new_area': LaunchConfiguration('minimum_new_area'),
            'use_frontier_selector': 'true',
            'frontier_forward_progress_weight': LaunchConfiguration(
                'frontier_forward_progress_weight'
            ),
            'frontier_forward_alignment_weight': LaunchConfiguration(
                'frontier_forward_alignment_weight'
            ),
            'frontier_reverse_penalty': LaunchConfiguration(
                'frontier_reverse_penalty'
            ),
            'use_exploration_supervisor': 'true',
            'exploration_expected_traversal_speed': LaunchConfiguration(
                'expected_traversal_speed'
            ),
            'exploration_max_traversal_timeout': LaunchConfiguration(
                'maximum_traversal_timeout'
            ),
        }.items(),
    )
    return LaunchDescription(arguments + [mapping])
