#!/usr/bin/env python3

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    RegisterEventHandler,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, Command, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    tb3_gazebo_dir = get_package_share_directory('turtlebot3_gazebo')
    generic_driver_dir = get_package_share_directory('generic_motor_driver')

    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz',
        default_value='True',
        description='Launch RViz with Nav2 default config',
    )
    headless_arg = DeclareLaunchArgument(
        'headless',
        default_value='False',
        description='If true, do not start Gazebo client',
    )
    slam_arg = DeclareLaunchArgument(
        'slam',
        default_value='True',
        description='Use SLAM (true) or localization with static map (false)',
    )
    world_arg = DeclareLaunchArgument(
        'world',
        default_value=os.path.join(generic_driver_dir, 'worlds', 'turtlebot3_world_spacious.world'),
        description='Gazebo Classic world model file',
    )
    map_arg = DeclareLaunchArgument(
        'map',
        default_value=os.path.join(nav2_bringup_dir, 'maps', 'turtlebot3_world.yaml'),
        description='Map YAML used when slam:=False',
    )
    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=PathJoinSubstitution([
            FindPackageShare('generic_motor_driver'),
            'config',
            'nav2_params.yaml',
        ]),
        description='Real robot Nav2 params file, rewritten to use simulation time',
    )
    spawn_x_arg = DeclareLaunchArgument(
        'spawn_x',
        default_value='11.9',
        description='Spawn X position (default is hallway center on east side)',
    )
    spawn_y_arg = DeclareLaunchArgument(
        'spawn_y',
        default_value='0.0',
        description='Spawn Y position',
    )
    spawn_z_arg = DeclareLaunchArgument(
        'spawn_z',
        default_value='0.01',
        description='Spawn Z position (kept low to avoid drop-induced drift impulse)',
    )
    cmd_vel_topic_arg = DeclareLaunchArgument(
        'cmd_vel_topic',
        default_value='cmd_vel_motor_sim',
        description='Gazebo differential-drive command topic',
    )
    use_motor_command_adapter_arg = DeclareLaunchArgument(
        'use_motor_command_adapter',
        default_value='True',
        description=(
            'Route cmd_vel through generic_motor_driver motor polarity/wiring '
            'math before Gazebo'
        ),
    )
    motor_adapter_input_topic_arg = DeclareLaunchArgument(
        'motor_adapter_input_topic',
        default_value='/cmd_vel',
        description=(
            'Velocity topic to convert into simulated physical motor-channel '
            'commands'
        ),
    )
    sim_motor_speeds_topic_arg = DeclareLaunchArgument(
        'sim_motor_speeds_topic',
        default_value='/sim_motor_speeds',
        description=(
            'Reconstructed [M1, M2] integer motor command topic for '
            'simulation/replay checks'
        ),
    )

    urdf_file = PathJoinSubstitution([
        FindPackageShare('create_description'),
        'urdf',
        'rectangular_robot.urdf.xacro',
    ])

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'robot_description': ParameterValue(
                Command([
                    'xacro ', urdf_file,
                    ' cmd_vel_topic:=', LaunchConfiguration('cmd_vel_topic'),
                ]),
                value_type=str,
            ),
        }],
    )

    gazebo_server = ExecuteProcess(
        cmd=[
            'gzserver',
            '-s', 'libgazebo_ros_init.so',
            '-s', 'libgazebo_ros_factory.so',
            LaunchConfiguration('world'),
        ],
        output='screen',
    )

    gazebo_client = ExecuteProcess(
        condition=IfCondition(PythonExpression(['not ', LaunchConfiguration('headless')])),
        cmd=['gzclient'],
        output='screen',
    )

    spawn_robot = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        output='screen',
        arguments=[
            '-entity', 'rectangular_robot',
            '-topic', 'robot_description',
            '-x', LaunchConfiguration('spawn_x'),
            '-y', LaunchConfiguration('spawn_y'),
            '-z', LaunchConfiguration('spawn_z'),
        ],
    )

    motor_command_adapter = Node(
        package='generic_motor_driver',
        executable='motor_command_sim_adapter.py',
        name='motor_command_sim_adapter',
        output='screen',
        condition=IfCondition(LaunchConfiguration('use_motor_command_adapter')),
        parameters=[{
            'input_topic': LaunchConfiguration('motor_adapter_input_topic'),
            'output_topic': PythonExpression([
                "'/' + '", LaunchConfiguration('cmd_vel_topic'), "'"
            ]),
            'motor_speeds_topic': LaunchConfiguration('sim_motor_speeds_topic'),
            'wheel_base': 0.61,
            'linear_command_sign': -1.0,
            'invert_left_motor': False,
            'invert_right_motor': True,
            'swap_motors': True,
            'max_motor_speed': 980.0,
            'use_sim_time': True,
        }],
    )

    twist_mux_node = Node(
        package='generic_motor_driver',
        executable='autonomy_twist_mux.py',
        name='autonomy_twist_mux',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'output_topic': '/cmd_vel',
            'joystick_topic': '/cmd_vel_joy',
            'behavior_topic': '/cmd_vel_behaviors',
            'wall_topic': '/cmd_vel_opencv_mapping',
            'navigation_topic': '/cmd_vel_navigation',
        }],
    )

    slam_toolbox_node = Node(
        parameters=[
            PathJoinSubstitution([
                FindPackageShare('generic_motor_driver'),
                'config',
                'mapper_params_online_async.yaml',
            ]),
            {'use_sim_time': True},
        ],
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        remappings=[
            ('/scan', 'scan'),
            ('/map', 'map'),
            ('/map_metadata', 'map_metadata'),
        ],
        condition=IfCondition(LaunchConfiguration('slam')),
    )

    localization_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('nav2_bringup'),
                'launch',
                'localization_launch.py',
            ])
        ]),
        condition=UnlessCondition(LaunchConfiguration('slam')),
        launch_arguments={
            'map': LaunchConfiguration('map'),
            'use_sim_time': 'True',
            'params_file': LaunchConfiguration('params_file'),
            'autostart': 'True',
            'use_composition': 'False',
        }.items(),
    )

    nav2_navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('generic_motor_driver'),
                'launch',
                'navigation_launch_mux.launch.py',
            ])
        ]),
        launch_arguments={
            'use_sim_time': 'True',
            'params_file': LaunchConfiguration('params_file'),
            'autostart': 'True',
            'use_composition': 'False',
        }.items(),
    )

    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('nav2_bringup'),
                'launch',
                'rviz_launch.py',
            ])
        ]),
        condition=IfCondition(LaunchConfiguration('use_rviz')),
        launch_arguments={
            'use_sim_time': 'True',
        }.items(),
    )

    return LaunchDescription([
        SetEnvironmentVariable(
            'GAZEBO_MODEL_PATH',
            os.path.join(tb3_gazebo_dir, 'models') + ':' + os.environ.get('GAZEBO_MODEL_PATH', '')
        ),
        SetEnvironmentVariable(
            'GAZEBO_RESOURCE_PATH',
            os.path.join(tb3_gazebo_dir, 'worlds') + ':' + os.environ.get('GAZEBO_RESOURCE_PATH', '')
        ),
        use_rviz_arg,
        headless_arg,
        slam_arg,
        world_arg,
        map_arg,
        params_file_arg,
        spawn_x_arg,
        spawn_y_arg,
        spawn_z_arg,
        cmd_vel_topic_arg,
        use_motor_command_adapter_arg,
        motor_adapter_input_topic_arg,
        sim_motor_speeds_topic_arg,
        gazebo_server,
        gazebo_client,
        robot_state_publisher_node,
        spawn_robot,
        motor_command_adapter,
        RegisterEventHandler(
            OnProcessExit(
                target_action=spawn_robot,
                on_exit=[
                    TimerAction(
                        period=1.0,
                        actions=[
                            twist_mux_node,
                            slam_toolbox_node,
                            localization_launch,
                            nav2_navigation,
                        ],
                    )
                ],
            )
        ),
        rviz,
    ])
