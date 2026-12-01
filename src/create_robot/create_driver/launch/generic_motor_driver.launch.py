#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():

    # Generic motor driver node
    generic_motor_driver_node = Node(
        package='generic_motor_driver',
        executable='generic_motor_driver',
        name='generic_motor_driver',
        output='screen',
        parameters=[LaunchConfiguration('wheel_covariance_file')],
        
        remappings=[
            ('cmd_vel', 'cmd_vel'),
            ('odom', 'odom'),
            ('joint_states', 'joint_states'),
        ]
    )

    return LaunchDescription([

        DeclareLaunchArgument('wheel_covariance_file', default_value=PathJoinSubstitution([
            FindPackageShare('generic_motor_driver'), 'config', 'wheel_odometry_covariance.yaml'])),
        Node(package='generic_motor_driver', executable='drive_command_authority.py',
             name='drive_command_authority', parameters=[{'mode': 'manual'}]),
        generic_motor_driver_node,
    ])

