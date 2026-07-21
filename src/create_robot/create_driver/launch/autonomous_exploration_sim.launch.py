#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Launch Gazebo, SLAM, Nav2, and the autonomous exploration supervisor."""
    headless = LaunchConfiguration('headless')
    use_rviz = LaunchConfiguration('use_rviz')
    wall_clearance = LaunchConfiguration('wall_clearance')
    wall_speed = LaunchConfiguration('wall_speed')
    wall_lost_timeout = LaunchConfiguration('wall_lost_timeout')
    forward_weight = LaunchConfiguration('frontier_forward_progress_weight')
    alignment_weight = LaunchConfiguration('frontier_forward_alignment_weight')
    reverse_penalty = LaunchConfiguration('frontier_reverse_penalty')
    attach_to_simulation = LaunchConfiguration('attach_to_simulation')
    wall_command_topic = LaunchConfiguration('wall_command_topic')

    simulator = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('generic_motor_driver'),
                'launch',
                'rectangular_classic_nav2_sim.launch.py',
            ])
        ),
        launch_arguments={
            'headless': headless,
            'use_rviz': 'False',
            'slam': 'True',
            'cmd_vel_topic': 'cmd_vel_muxed',
        }.items(),
        condition=UnlessCondition(attach_to_simulation),
    )

    wall_follower = Node(
        package='generic_motor_driver',
        executable='opencv_hallway_mapping_driver.py',
        name='opencv_hallway_mapping_driver',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'scan_topic': '/scan',
            'cmd_topic': wall_command_topic,
            'enabled': False,
            'linear_speed': ParameterValue(wall_speed, value_type=float),
            'crawl_speed': 0.12,
            'wall_lost_timeout': ParameterValue(
                wall_lost_timeout, value_type=float
            ),
            'heading_gain': ParameterValue(
                LaunchConfiguration('wall_heading_gain'), value_type=float
            ),
            'center_gain': ParameterValue(
                LaunchConfiguration('wall_distance_gain'), value_type=float
            ),
            'turn_left_speed': ParameterValue(
                LaunchConfiguration('wall_turn_speed'), value_type=float
            ),
            'stop_distance': ParameterValue(
                LaunchConfiguration('wall_front_stop_distance'), value_type=float
            ),
            'emergency_body_clearance': ParameterValue(
                LaunchConfiguration('wall_emergency_clearance'), value_type=float
            ),
            'desired_single_wall_clearance': ParameterValue(
                wall_clearance, value_type=float
            ),
        }],
    )
    progress_monitor = Node(
        package='generic_motor_driver',
        executable='mapping_progress_monitor.py',
        name='mapping_progress_monitor',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )
    frontier_selector = Node(
        package='generic_motor_driver',
        executable='frontier_selector.py',
        name='frontier_selector',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'minimum_cluster_size': 8,
            'obstacle_clearance': 0.45,
            'maximum_candidates': 20,
            'forward_progress_weight': ParameterValue(
                forward_weight, value_type=float
            ),
            'forward_alignment_weight': ParameterValue(
                alignment_weight, value_type=float
            ),
            'reverse_frontier_penalty': ParameterValue(
                reverse_penalty, value_type=float
            ),
        }],
    )
    supervisor = Node(
        package='generic_motor_driver',
        executable='exploration_supervisor.py',
        name='exploration_supervisor',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'auto_start': True,
            'expected_traversal_speed': 0.12,
            'maximum_traversal_timeout': 1800.0,
        }],
    )
    traveled_path = Node(
        package='generic_motor_driver',
        executable='traveled_path_publisher.py',
        name='traveled_path_publisher',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )
    command_mux = Node(
        package='generic_motor_driver',
        executable='autonomy_twist_mux.py',
        name='autonomous_sim_twist_mux',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'output_topic': '/cmd_vel_muxed',
            'joystick_topic': '',
            'behavior_topic': '',
            'wall_topic': '/cmd_vel_opencv_mapping',
            'navigation_topic': '/cmd_vel',
        }],
        condition=UnlessCondition(attach_to_simulation),
    )
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=[
            '-d',
            PathJoinSubstitution([
                FindPackageShare('generic_motor_driver'),
                'rviz',
                'mapping.rviz',
            ]),
        ],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(use_rviz),
    )

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='False'),
        DeclareLaunchArgument('use_rviz', default_value='True'),
        DeclareLaunchArgument('wall_clearance', default_value='1.0'),
        DeclareLaunchArgument('wall_speed', default_value='0.25'),
        DeclareLaunchArgument('wall_lost_timeout', default_value='10.0'),
        DeclareLaunchArgument('wall_heading_gain', default_value='1.25'),
        DeclareLaunchArgument('wall_distance_gain', default_value='0.85'),
        DeclareLaunchArgument('wall_turn_speed', default_value='0.30'),
        DeclareLaunchArgument('wall_front_stop_distance', default_value='0.45'),
        DeclareLaunchArgument('wall_emergency_clearance', default_value='0.15'),
        DeclareLaunchArgument('frontier_forward_progress_weight', default_value='4.0'),
        DeclareLaunchArgument('frontier_forward_alignment_weight', default_value='12.0'),
        DeclareLaunchArgument('frontier_reverse_penalty', default_value='30.0'),
        DeclareLaunchArgument('attach_to_simulation', default_value='False'),
        DeclareLaunchArgument(
            'wall_command_topic', default_value='/cmd_vel_opencv_mapping'
        ),
        simulator,
        command_mux,
        wall_follower,
        progress_monitor,
        frontier_selector,
        supervisor,
        traveled_path,
        rviz,
    ])
