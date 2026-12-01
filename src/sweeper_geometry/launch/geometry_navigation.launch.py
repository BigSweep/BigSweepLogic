"""Isolated opt-in navigation; never starts or connects a hardware driver."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params = PathJoinSubstitution([FindPackageShare('sweeper_geometry'), 'config', 'geometry.yaml'])
    common = [params, {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}]
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        Node(package='sweeper_geometry', executable='geometry_navigator', name='geometry_navigator',
             parameters=common, output='screen'),
        Node(package='sweeper_geometry', executable='velocity_safety', name='velocity_safety',
             parameters=common, output='screen'),
    ])
