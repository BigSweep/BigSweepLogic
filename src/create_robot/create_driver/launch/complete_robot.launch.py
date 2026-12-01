#!/usr/bin/env python3

from launch.conditions import IfCondition
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import PythonExpression, Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from launch.launch_description_sources import PythonLaunchDescriptionSource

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
    dev_arg = DeclareLaunchArgument(
        'dev',
        default_value='/dev/ttyUSB0',
        description='Serial device path for motor controller'
    )
    
    baud_arg = DeclareLaunchArgument(
        'baud',
        default_value='115200',
        description='Serial baud rate for motor controller'
    )
    
    relay_dev_arg = DeclareLaunchArgument(
        'relay_dev',
        default_value='/dev/ttyACM0',
        description='Serial device path for Arduino relay controller'
    )
    
    relay_status_rate_arg = DeclareLaunchArgument(
        'relay_status_publish_rate',
        default_value='1.0',
        description='Relay status publishing rate (Hz)'
    )
    
    loop_hz_arg = DeclareLaunchArgument(
        'loop_hz',
        default_value='20.0',
        description='Update loop frequency (Hz) - higher = lower latency but more CPU'
    )
    
    max_motor_speed_arg = DeclareLaunchArgument(
        'max_motor_speed',
        default_value='1000.0',
        description='Maximum motor speed'
    )
    
    base_frame_arg = DeclareLaunchArgument(
        'base_frame',
        default_value='base_footprint',
        description='Base frame ID'
    )
    
    odom_frame_arg = DeclareLaunchArgument(
        'odom_frame',
        default_value='odom',
        description='Odometry frame ID'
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

    urdf_file = PathJoinSubstitution([
        FindPackageShare('create_description'),
        'urdf',
        'create_2.urdf.xacro'
    ])

    # Robot state publisher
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

    # Note: joint_state_publisher is not needed since generic_motor_driver publishes joint states
    # Joint state publisher (for manual testing - disabled to avoid conflicts)
    # joint_state_publisher_node = Node(
    #     package='joint_state_publisher',
    #     executable='joint_state_publisher',
    #     name='joint_state_publisher',
    #     output='screen',
    #     parameters=[{
    #         'use_sim_time': LaunchConfiguration('use_sim_time')
    #     }]
    # )

    drive_authority = Node(
        package='generic_motor_driver', executable='drive_command_authority.py',
        name='drive_command_authority', output='screen',
        parameters=[{'mode': 'manual', 'command_frame': LaunchConfiguration('base_frame')}],
    )

    # Generic motor driver
    motor_driver_node = Node(
        package='generic_motor_driver',
        executable='generic_motor_driver',
        name='generic_motor_driver',
        output='screen',
        parameters=[LaunchConfiguration('wheel_covariance_file'), {
            'dev': LaunchConfiguration('dev'),
            'baud': LaunchConfiguration('baud'),
            'loop_hz': LaunchConfiguration('loop_hz'),
            'max_motor_speed': LaunchConfiguration('max_motor_speed'),
            'base_frame': LaunchConfiguration('base_frame'),
            'odom_frame': LaunchConfiguration('odom_frame'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }]
    )

    # Relay controller
    relay_controller_node = Node(
        condition=IfCondition(LaunchConfiguration('use_relay')),
        package='generic_motor_driver',
        executable='relay_controller',
        name='relay_controller',
        output='screen',
        parameters=[{
            'dev': LaunchConfiguration('relay_dev'),
            'baud': LaunchConfiguration('baud'),
            'status_publish_rate': LaunchConfiguration('relay_status_publish_rate'),
        }]
    )

    # Note: Static transform from base_footprint to base_link is NOT needed
    # because the URDF already defines this relationship via base_footprint_joint
    # (base_link is 0.017m above base_footprint as defined in the URDF)
    # robot_state_publisher will automatically publish this transform from the URDF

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
                'robot_view.rviz'
            ])
        ]
    )

    # Optional: Navigation stack (uncomment if you want to add navigation)
    # nav2_launch = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource([
    #         PathJoinSubstitution([
    #             FindPackageShare('nav2_bringup'),
    #             'launch',
    #             'navigation_launch.py'
    #         ])
    #     ]),
    #     launch_arguments={
    #         'use_sim_time': LaunchConfiguration('use_sim_time'),
    #         'params_file': PathJoinSubstitution([
    #             FindPackageShare('generic_motor_driver'),
    #             'config',
    #             'nav2_params.yaml'
    #         ])
    #     }.items()
    # )

    return LaunchDescription([
        # Launch arguments
        dev_arg,
        baud_arg,
        wheel_covariance_file_arg,
        use_relay_arg,
        use_d455_arg,
        use_d455_imu_arg,
        d455_serial_arg,
        use_d455_navigation_arg,
        use_d455_rgbd_arg,
        relay_dev_arg,
        relay_status_rate_arg,
        loop_hz_arg,
        max_motor_speed_arg,
        base_frame_arg,
        odom_frame_arg,
        use_sim_time_arg,
        rviz_arg,
        
        # Nodes
        robot_state_publisher_node,
        # joint_state_publisher_node,  # Disabled - motor driver publishes joint states
        motor_driver_node,
        drive_authority,
        d455_launch,
        relay_controller_node,
        # static_transform_node,  # Not needed - URDF defines base_footprint to base_link
        rviz_node,
        
        # Optional navigation
        # nav2_launch,
    ])
