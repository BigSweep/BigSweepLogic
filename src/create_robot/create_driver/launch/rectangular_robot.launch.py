#!/usr/bin/env python3

from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, Command, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory, PackageNotFoundError

def generate_launch_description():
    wheel_covariance_file_arg = DeclareLaunchArgument(
        'wheel_covariance_file',
        default_value=PathJoinSubstitution([
            FindPackageShare('generic_motor_driver'), 'config', 'wheel_odometry_covariance.yaml']),
        description='Wheel odometry measurement covariance parameters')
    use_relay_arg = DeclareLaunchArgument(
        'use_relay', default_value='false',
        description='Enable the optional Arduino relay board and its legacy IMU')
    use_d455_arg = DeclareLaunchArgument(
        'use_d455', default_value='true',
        description='Start the mounted D455 on the physical robot (disabled with simulation time)')
    use_d455_imu_arg = DeclareLaunchArgument(
        'use_d455_imu', default_value='false',
        description='Opt in to D455 gyro fusion only after bias calibration; disabled after live bias check')
    use_d455_navigation_arg = DeclareLaunchArgument(
        'use_d455_navigation', default_value='true',
        description='Use reduced-rate native-depth cloud for local obstacle detection')
    use_d455_rgbd_arg = DeclareLaunchArgument(
        'use_d455_rgbd', default_value='false',
        description='Enable native RGB frames for later RGB-D reconstruction')
    d455_serial_arg = DeclareLaunchArgument('d455_serial', default_value='_039222250294')
    d455_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('generic_motor_driver'), 'launch', 'realsense_d455.launch.py'])),
        launch_arguments={
            'serial_no': LaunchConfiguration('d455_serial'),
            'enable_pointcloud': 'false',
            'enable_navigation_cloud': LaunchConfiguration('use_d455_navigation'),
            'enable_rgbd': LaunchConfiguration('use_d455_rgbd'),
            'enable_imu': 'true',
            'publish_mount_tf': 'false',
        }.items(),
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration('use_d455'), "'.lower() == 'true' and '",
            LaunchConfiguration('use_sim_time'), "'.lower() != 'true'"])),
    )

    # Declare launch arguments
    
    joy_dev_arg = DeclareLaunchArgument(
        'joy_dev',
        default_value='/dev/input/js0',
        description='Joystick device path'
    )

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation time'
    )
    
    rviz_arg = DeclareLaunchArgument(
        'rviz',
        default_value='true',
        description='Launch RViz'
    )

    relay_dev_arg = DeclareLaunchArgument(
        'relay_dev',
        default_value='/dev/ttyACM0',
        description='Serial device path for relay controller'
    )

    ekf_params_file_arg = DeclareLaunchArgument(
        'ekf_params_file',
        default_value=PathJoinSubstitution([
            FindPackageShare('generic_motor_driver'),
            'config',
            PythonExpression([
                "'ekf_odom_imu.yaml' if '", LaunchConfiguration('use_sim_time'),
                "'.lower() == 'true' else ('ekf_d455.yaml' if '",
                LaunchConfiguration('use_d455'), "'.lower() == 'true' and '",
                LaunchConfiguration('use_d455_imu'), "'.lower() == 'true' else (",
                "'ekf_odom_imu.yaml' if '", LaunchConfiguration('use_relay'),
                "'.lower() == 'true' else 'ekf_wheel_only.yaml'))"] )
        ]),
        description='Full path to the robot_localization EKF parameters file'
    )

    use_ekf_arg = DeclareLaunchArgument(
        'use_ekf',
        default_value='true',
        description='Let robot_localization publish odom->base_footprint instead of raw wheel odom',
    )
    
    # Get the URDF file path
    urdf_file = PathJoinSubstitution([
        FindPackageShare('create_description'),
        'urdf',
        'rectangular_robot.urdf.xacro'
    ])
    
    # Robot state publisher with xacro processing
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'robot_description': ParameterValue(Command(['xacro ', urdf_file]), value_type=str)
        }]
    )

    # Generic motor driver with rectangular robot parameters
    drive_authority = Node(
        package='generic_motor_driver', executable='drive_command_authority.py',
        name='drive_command_authority', output='screen',
        parameters=[{'mode': 'manual', 'command_frame': 'base_footprint'}],
    )

    motor_driver_node = Node(
        package='generic_motor_driver',
        executable='generic_motor_driver',
        name='generic_motor_driver',
        output='screen',
        parameters=[LaunchConfiguration('wheel_covariance_file'), {
            'base_frame': 'base_footprint',
            'odom_frame': 'odom',
            # Default to raw wheel odom TF so basic robot bringup always has odom->base_footprint.
            # When use_ekf:=true, robot_localization owns that transform instead.
            'publish_tf': ParameterValue(
                PythonExpression(["'", LaunchConfiguration('use_ekf'), "' == 'false'"]),
                value_type=bool,
            ),
            'joint_names': ['left_rear_wheel_joint', 'right_rear_wheel_joint'],
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }],
        remappings=[
            ('odom', PythonExpression([
                "'/wheel/odometry' if '", LaunchConfiguration('use_ekf'),
                "' == 'true' else '/odom'",
            ])),
        ],
    )

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[
            LaunchConfiguration('ekf_params_file'),
            {'use_sim_time': LaunchConfiguration('use_sim_time')},
        ],
        remappings=[
            ('odometry/filtered', '/odom'),
        ],
        condition=IfCondition(LaunchConfiguration('use_ekf')),
    )

    # Relay controller node
    relay_controller_node = Node(
        condition=IfCondition(LaunchConfiguration('use_relay')),
        package='generic_motor_driver',
        executable='relay_controller',
        name='relay_controller',
        output='screen',
        parameters=[{
            'dev': LaunchConfiguration('relay_dev'),
            'baud': 115200,
            'status_publish_rate': 1.0,
        }]
    )

    # Joystick node
    joy_node = Node(
        package='joy',
        executable='joy_node',
        name='joy_node',
        output='screen',
        parameters=[{
            'dev': LaunchConfiguration('joy_dev'),
            'deadzone': 0.2,
            'autorepeat_rate': 20.0,
        }]
    )

    # Teleop twist node for cmd_vel driving
    teleop_twist_joy_node = Node(
        package='teleop_twist_joy',
        executable='teleop_node',
        name='teleop_twist_joy_node',
        output='screen',
        parameters=[
            PathJoinSubstitution([
                FindPackageShare('generic_motor_driver'),
                'config',
                'xbox_twist_mux.config.yaml'
            ])
        ],
        remappings=[('/cmd_vel', '/cmd_vel_joy')]
    )

    # Optional relay button mapping node (requires joy_teleop package).
    relay_button_node = None
    try:
        get_package_share_directory('joy_teleop')
        relay_button_node = Node(
            condition=IfCondition(LaunchConfiguration('use_relay')),
            package='joy_teleop',
            executable='joy_teleop',
            name='relay_button_teleop',
            output='screen',
            parameters=[
                PathJoinSubstitution([
                    FindPackageShare('generic_motor_driver'),
                    'config',
                    'xbox_relay_buttons.yaml'
                ])
            ]
        )
    except PackageNotFoundError:
        relay_button_node = None

    # Note: base_footprint to base_link transform is defined in URDF, no need for static transform

    # RViz
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=[
            '-d',
            PathJoinSubstitution([
                FindPackageShare('generic_motor_driver'),
                'rviz',
                'rectangular_robot.rviz'
            ])
        ],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    launch_items = [
        # Launch arguments
        joy_dev_arg,
        use_sim_time_arg,
        rviz_arg,
        wheel_covariance_file_arg,
        use_relay_arg,
        use_d455_arg,
        use_d455_imu_arg,
        d455_serial_arg,
        use_d455_navigation_arg,
        use_d455_rgbd_arg,
        relay_dev_arg,
        ekf_params_file_arg,
        use_ekf_arg,
        
        # Nodes
        robot_state_publisher_node,
        motor_driver_node,
        drive_authority,
        d455_launch,
        relay_controller_node,
        ekf_node,
        joy_node,
        teleop_twist_joy_node,
        rviz_node,
    ]

    if relay_button_node is not None:
        launch_items.append(relay_button_node)

    return LaunchDescription(launch_items)
