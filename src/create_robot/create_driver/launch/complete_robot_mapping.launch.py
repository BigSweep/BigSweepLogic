#!/usr/bin/env python3

from nav2_common.launch import RewrittenYaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, Command, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
import os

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

    configured_nav2_params = RewrittenYaml(
        source_file=LaunchConfiguration('nav2_params_file'),
        param_rewrites={
            'local_costmap.local_costmap.ros__parameters.d455_obstacle_layer.enabled':
                PythonExpression(["'", LaunchConfiguration('use_d455'),
                                  "'.lower() == 'true' and '",
                                  LaunchConfiguration('use_d455_navigation'),
                                  "'.lower() == 'true' and '",
                                  LaunchConfiguration('use_sim_time'), "'.lower() != 'true'"]),
        }, convert_types=True)

    # Declare launch arguments
    joy_dev_arg = DeclareLaunchArgument(
        'joy_dev',
        default_value='/dev/input/js0',
        description='Joystick device path'
    )

    
    relay_dev_arg = DeclareLaunchArgument(
        'relay_dev',
        default_value='/dev/ttyACM0',
        description='Serial device path for Arduino relay controller'
    )
    
    relay_baud_arg = DeclareLaunchArgument(
        'relay_baud',
        default_value='115200',
        description='Serial baud rate for Arduino relay controller'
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
    
    rviz_config_arg = DeclareLaunchArgument(
        'rviz_config',
        default_value=PathJoinSubstitution([
            FindPackageShare('generic_motor_driver'),
            'rviz',
            'mapping.rviz'
        ]),
        description='Path to RViz config file'
    )
    
    lidar_dev_arg = DeclareLaunchArgument(
        'lidar_dev',
        default_value='/dev/lidar',
        description='Serial device path for lidar'
    )
    
    lidar_baud_arg = DeclareLaunchArgument(
        'lidar_baud',
        default_value='115200',
        description='Serial baud rate for lidar'
    )
    
    lidar_frame_arg = DeclareLaunchArgument(
        'lidar_frame',
        default_value='laser_frame',
        description='Frame ID for lidar scan messages'
    )
    
    # SLAM Toolbox arguments
    slam_toolbox_params_arg = DeclareLaunchArgument(
        'slam_params_file',
        default_value=PathJoinSubstitution([
            FindPackageShare('generic_motor_driver'),
            'config',
            'mapper_params_online_async.yaml'
        ]),
        description='Full path to the SLAM parameters file to use'
    )
    
    # Nav2 arguments
    nav2_params_file_arg = DeclareLaunchArgument(
        'nav2_params_file',
        default_value=PathJoinSubstitution([
            FindPackageShare('generic_motor_driver'),
            'config',
            'nav2_params.yaml'
        ]),
        description='Nav2 Humble baseline matched to the rectangular robot footprint'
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
    
    use_nav2_arg = DeclareLaunchArgument(
        'use_nav2',
        default_value='true',
        description='Enable Nav2 navigation stack'
    )
    use_opencv_mapping_driver_arg = DeclareLaunchArgument(
        'use_opencv_mapping_driver',
        default_value='false',
        description='Enable live OpenCV lidar hallway-center driving while SLAM maps',
    )
    opencv_mapping_initially_enabled_arg = DeclareLaunchArgument(
        'opencv_mapping_initially_enabled',
        default_value='true',
        description='Allow the wall follower to publish immediately at startup',
    )
    opencv_mapping_speed_arg = DeclareLaunchArgument(
        'opencv_mapping_speed',
        default_value='0.25',
        description='Forward speed for the live OpenCV hallway mapping driver',
    )
    opencv_mapping_clearance_arg = DeclareLaunchArgument(
        'opencv_mapping_wall_clearance',
        default_value='1.0',
        description='Desired clearance from the right wall in meters',
    )
    opencv_mapping_wall_lost_timeout_arg = DeclareLaunchArgument(
        'opencv_mapping_wall_lost_timeout',
        default_value='10.0',
        description='Seconds to search right before reporting that the wall is lost',
    )
    opencv_mapping_heading_gain_arg = DeclareLaunchArgument(
        'opencv_mapping_heading_gain', default_value='1.25'
    )
    opencv_mapping_distance_gain_arg = DeclareLaunchArgument(
        'opencv_mapping_distance_gain', default_value='0.85'
    )
    opencv_mapping_turn_speed_arg = DeclareLaunchArgument(
        'opencv_mapping_turn_speed', default_value='0.30'
    )
    opencv_mapping_front_stop_distance_arg = DeclareLaunchArgument(
        'opencv_mapping_front_stop_distance', default_value='0.45'
    )
    opencv_mapping_emergency_clearance_arg = DeclareLaunchArgument(
        'opencv_mapping_emergency_clearance', default_value='0.15'
    )
    opencv_mapping_crawl_speed_arg = DeclareLaunchArgument(
        'opencv_mapping_crawl_speed',
        default_value='0.25',
        description='Reduced speed when the live OpenCV hallway mapping driver is uncertain',
    )
    opencv_mapping_lookahead_arg = DeclareLaunchArgument(
        'opencv_mapping_lookahead',
        default_value='1.2',
        description='Meters ahead used for live hallway center detection',
    )
    opencv_mapping_min_wall_points_arg = DeclareLaunchArgument(
        'opencv_mapping_min_wall_points',
        default_value='5',
        description='Minimum lidar points needed to trust a wall fit',
    )
    opencv_mapping_search_forward_arg = DeclareLaunchArgument(
        'opencv_mapping_search_forward',
        default_value='true',
        description='Creep forward when the front is clear but hallway walls are not confidently detected',
    )
    use_mapping_progress_monitor_arg = DeclareLaunchArgument(
        'use_mapping_progress_monitor',
        default_value='true',
        description='Monitor rolling map information gain and robot motion',
    )
    mapping_progress_window_arg = DeclareLaunchArgument(
        'mapping_progress_window',
        default_value='25.0',
        description='Rolling information-gain window in seconds',
    )
    mapping_min_new_area_arg = DeclareLaunchArgument(
        'mapping_min_new_area',
        default_value='0.50',
        description='Minimum newly known map area per rolling window in square meters',
    )
    use_frontier_selector_arg = DeclareLaunchArgument(
        'use_frontier_selector',
        default_value='true',
        description='Detect, validate, and score exploration frontier goals',
    )
    frontier_min_cluster_arg = DeclareLaunchArgument(
        'frontier_min_cluster_size',
        default_value='8',
        description='Minimum connected frontier cells required for a candidate',
    )
    frontier_clearance_arg = DeclareLaunchArgument(
        'frontier_obstacle_clearance',
        default_value='0.45',
        description='Required obstacle clearance around frontier goals in meters',
    )
    frontier_forward_weight_arg = DeclareLaunchArgument(
        'frontier_forward_progress_weight',
        default_value='4.0',
        description='Reward per meter that a frontier advances ahead of the robot',
    )
    frontier_alignment_weight_arg = DeclareLaunchArgument(
        'frontier_forward_alignment_weight',
        default_value='12.0',
        description='Reward for frontiers aligned with the current travel direction',
    )
    frontier_reverse_penalty_arg = DeclareLaunchArgument(
        'frontier_reverse_penalty',
        default_value='30.0',
        description='Penalty applied to frontiers behind the robot',
    )
    use_exploration_supervisor_arg = DeclareLaunchArgument(
        'use_exploration_supervisor',
        default_value='false',
        description='Automatically arbitrate wall following and frontier navigation',
    )
    exploration_expected_speed_arg = DeclareLaunchArgument(
        'exploration_expected_traversal_speed',
        default_value='0.12',
        description='Conservative average speed used to calculate frontier travel allowance',
    )
    exploration_max_timeout_arg = DeclareLaunchArgument(
        'exploration_max_traversal_timeout',
        default_value='1800.0',
        description='Maximum time allowed for one frontier traversal in seconds',
    )

    use_twist_mux = PythonExpression([
        "'", LaunchConfiguration('use_nav2'), "' == 'true' or '",
        LaunchConfiguration('use_opencv_mapping_driver'), "' == 'true'",
    ])

    # Get URDF file path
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
        }],
    )

    # Generic motor driver
    motor_driver_node = Node(
        package='generic_motor_driver',
        executable='generic_motor_driver',
        name='generic_motor_driver',
        output='screen',
        parameters=[LaunchConfiguration('wheel_covariance_file'), {
            'base_frame': 'base_footprint',
            'odom_frame': 'odom',
            # Default to raw wheel odom TF so SLAM/Nav2 always has odom->base_footprint.
            # When use_ekf:=true, robot_localization owns that transform instead.
            'publish_tf': ParameterValue(
                PythonExpression(["'", LaunchConfiguration('use_ekf'), "' == 'false'"]),
                value_type=bool,
            ),
            # Must match URDF joint names so robot_state_publisher can publish wheel TF.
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

    # Relay controller
    relay_controller_node = Node(
        condition=IfCondition(LaunchConfiguration('use_relay')),
        package='generic_motor_driver',
        executable='relay_controller',
        name='relay_controller',
        output='screen',
        parameters=[{
            'dev': LaunchConfiguration('relay_dev'),
            'baud': LaunchConfiguration('relay_baud'),
        }]
    )

    # Joystick node (same behavior as rectangular_robot launch)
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

    # Teleop: with Nav2+mux -> cmd_vel_joy (high priority in twist_mux). Nav2 off -> /cmd_vel directly.
    teleop_twist_joy_muxed = Node(
        package='teleop_twist_joy',
        executable='teleop_node',
        name='teleop_twist_joy_node',
        output='screen',
        parameters=[
            PathJoinSubstitution([
                FindPackageShare('generic_motor_driver'),
                'config',
                'xbox_twist_mux.config.yaml',
            ])
        ],
        remappings=[('/cmd_vel', '/cmd_vel_joy')],
        condition=IfCondition(use_twist_mux),
    )
    teleop_twist_joy_direct = Node(
        package='teleop_twist_joy',
        executable='teleop_node',
        name='teleop_twist_joy_node',
        output='screen',
        parameters=[
            PathJoinSubstitution([
                FindPackageShare('teleop_twist_joy'),
                'config',
                'xbox.config.yaml'
            ])
        ],
        remappings=[('/cmd_vel', '/cmd_vel')],
        condition=UnlessCondition(use_twist_mux),
    )

    # Mux: joystick (100) > behaviors (50) > navigation (10) -> /cmd_vel
    twist_mux_node = Node(
        package='generic_motor_driver',
        executable='autonomy_twist_mux.py',
        name='autonomy_twist_mux',
        output='screen',
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'output_topic': '/cmd_vel',
            'joystick_topic': '/cmd_vel_joy',
            'behavior_topic': '/cmd_vel_behaviors',
            'wall_topic': '/cmd_vel_opencv_mapping',
            'navigation_topic': '/cmd_vel_navigation',
        }],
        condition=IfCondition(use_twist_mux),
    )

    opencv_mapping_driver_node = Node(
        package='generic_motor_driver',
        executable='opencv_hallway_mapping_driver.py',
        name='opencv_hallway_mapping_driver',
        output='screen',
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'scan_topic': '/scan',
            'cmd_topic': '/cmd_vel_opencv_mapping',
            'enabled': ParameterValue(
                LaunchConfiguration('opencv_mapping_initially_enabled'),
                value_type=bool,
            ),
            'linear_speed': ParameterValue(
                LaunchConfiguration('opencv_mapping_speed'),
                value_type=float,
            ),
            'crawl_speed': ParameterValue(
                LaunchConfiguration('opencv_mapping_crawl_speed'),
                value_type=float,
            ),
            'lookahead_distance': ParameterValue(
                LaunchConfiguration('opencv_mapping_lookahead'),
                value_type=float,
            ),
            'desired_single_wall_clearance': ParameterValue(
                LaunchConfiguration('opencv_mapping_wall_clearance'),
                value_type=float,
            ),
            'wall_lost_timeout': ParameterValue(
                LaunchConfiguration('opencv_mapping_wall_lost_timeout'),
                value_type=float,
            ),
            'heading_gain': ParameterValue(
                LaunchConfiguration('opencv_mapping_heading_gain'), value_type=float
            ),
            'center_gain': ParameterValue(
                LaunchConfiguration('opencv_mapping_distance_gain'), value_type=float
            ),
            'turn_left_speed': ParameterValue(
                LaunchConfiguration('opencv_mapping_turn_speed'), value_type=float
            ),
            'stop_distance': ParameterValue(
                LaunchConfiguration('opencv_mapping_front_stop_distance'),
                value_type=float,
            ),
            'emergency_body_clearance': ParameterValue(
                LaunchConfiguration('opencv_mapping_emergency_clearance'),
                value_type=float,
            ),
            'min_wall_points': ParameterValue(
                LaunchConfiguration('opencv_mapping_min_wall_points'),
                value_type=int,
            ),
            'search_forward_when_uncertain': ParameterValue(
                LaunchConfiguration('opencv_mapping_search_forward'),
                value_type=bool,
            ),
        }],
        condition=IfCondition(LaunchConfiguration('use_opencv_mapping_driver')),
    )

    mapping_progress_monitor_node = Node(
        package='generic_motor_driver',
        executable='mapping_progress_monitor.py',
        name='mapping_progress_monitor',
        output='screen',
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'progress_window': ParameterValue(
                LaunchConfiguration('mapping_progress_window'), value_type=float
            ),
            'minimum_new_area': ParameterValue(
                LaunchConfiguration('mapping_min_new_area'), value_type=float
            ),
            'minimum_residence_time': 15.0,
            'stagnation_confirmations': 3,
            'motion_window': 10.0,
            'minimum_motion': 0.10,
        }],
        condition=IfCondition(LaunchConfiguration('use_mapping_progress_monitor')),
    )

    frontier_selector_node = Node(
        package='generic_motor_driver',
        executable='frontier_selector.py',
        name='frontier_selector',
        output='screen',
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'minimum_cluster_size': ParameterValue(
                LaunchConfiguration('frontier_min_cluster_size'), value_type=int
            ),
            'obstacle_clearance': ParameterValue(
                LaunchConfiguration('frontier_obstacle_clearance'), value_type=float
            ),
            'maximum_candidates': 20,
            'evaluation_frequency': 0.5,
            'replacement_margin': 0.20,
            'blacklist_duration': 120.0,
            'forward_progress_weight': ParameterValue(
                LaunchConfiguration('frontier_forward_progress_weight'),
                value_type=float,
            ),
            'forward_alignment_weight': ParameterValue(
                LaunchConfiguration('frontier_forward_alignment_weight'),
                value_type=float,
            ),
            'reverse_frontier_penalty': ParameterValue(
                LaunchConfiguration('frontier_reverse_penalty'), value_type=float
            ),
        }],
        condition=IfCondition(LaunchConfiguration('use_frontier_selector')),
    )

    exploration_supervisor_node = Node(
        package='generic_motor_driver',
        executable='exploration_supervisor.py',
        name='exploration_supervisor',
        output='screen',
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'auto_start': True,
            'cycle_frequency': 2.0,
            'handoff_delay': 0.75,
            'no_frontier_timeout': 15.0,
            'maximum_consecutive_failures': 3,
            'recovery_pause': 5.0,
            'expected_traversal_speed': ParameterValue(
                LaunchConfiguration('exploration_expected_traversal_speed'),
                value_type=float,
            ),
            'traversal_time_multiplier': 2.0,
            'minimum_traversal_timeout': 60.0,
            'maximum_traversal_timeout': ParameterValue(
                LaunchConfiguration('exploration_max_traversal_timeout'),
                value_type=float,
            ),
            'navigation_stall_timeout': 45.0,
            'navigation_progress_distance': 0.15,
        }],
        condition=IfCondition(LaunchConfiguration('use_exploration_supervisor')),
    )

    traveled_path_node = Node(
        package='generic_motor_driver',
        executable='traveled_path_publisher.py',
        name='traveled_path_publisher',
        output='screen',
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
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

    # RPLidar node
    lidar_node = Node(
        package='rplidar_ros',
        executable='rplidar_node',
        name='rplidar_node',
        condition=IfCondition(LaunchConfiguration('use_lidar')),
        output='screen',
        parameters=[{
            'serial_port': LaunchConfiguration('lidar_dev'),
            'serial_baudrate': LaunchConfiguration('lidar_baud'),
            'frame_id': LaunchConfiguration('lidar_frame'),
            'inverted': False,
            'angle_compensate': True,
        }],
        remappings=[
            ('scan', 'scan'),
        ]
    )

    # SLAM Toolbox node (for mapping)
    slam_toolbox_node = Node(
        parameters=[
            LaunchConfiguration('slam_params_file'),
            {'use_sim_time': LaunchConfiguration('use_sim_time')}
        ],
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        remappings=[
            ('/scan', 'scan'),
            ('/map', 'map'),
            ('/map_metadata', 'map_metadata'),
        ]
    )

    # Nav2 (mux-friendly: no direct /cmd_vel; outputs cmd_vel_navigation + cmd_vel_behaviors)
    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('generic_motor_driver'),
                'launch',
                'navigation_launch_mux.launch.py'
            ])
        ]),
        condition=IfCondition(LaunchConfiguration('use_nav2')),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'params_file': configured_nav2_params,
        }.items()
    )

    # RViz (configured for fullscreen mapping view)
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', LaunchConfiguration('rviz_config')],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    launch_items = [
        DeclareLaunchArgument('use_lidar', default_value='true'),
        # Launch arguments
        joy_dev_arg,
        wheel_covariance_file_arg,
        use_relay_arg,
        use_d455_arg,
        use_d455_imu_arg,
        d455_serial_arg,
        use_d455_navigation_arg,
        use_d455_rgbd_arg,
        relay_dev_arg,
        relay_baud_arg,
        use_sim_time_arg,
        rviz_arg,
        rviz_config_arg,
        lidar_dev_arg,
        lidar_baud_arg,
        lidar_frame_arg,
        slam_toolbox_params_arg,
        nav2_params_file_arg,
        ekf_params_file_arg,
        use_ekf_arg,
        use_nav2_arg,
        use_opencv_mapping_driver_arg,
        opencv_mapping_initially_enabled_arg,
        opencv_mapping_speed_arg,
        opencv_mapping_clearance_arg,
        opencv_mapping_wall_lost_timeout_arg,
        opencv_mapping_heading_gain_arg,
        opencv_mapping_distance_gain_arg,
        opencv_mapping_turn_speed_arg,
        opencv_mapping_front_stop_distance_arg,
        opencv_mapping_emergency_clearance_arg,
        opencv_mapping_crawl_speed_arg,
        opencv_mapping_lookahead_arg,
        opencv_mapping_min_wall_points_arg,
        opencv_mapping_search_forward_arg,
        use_mapping_progress_monitor_arg,
        mapping_progress_window_arg,
        mapping_min_new_area_arg,
        use_frontier_selector_arg,
        frontier_min_cluster_arg,
        frontier_clearance_arg,
        frontier_forward_weight_arg,
        frontier_alignment_weight_arg,
        frontier_reverse_penalty_arg,
        use_exploration_supervisor_arg,
        exploration_expected_speed_arg,
        exploration_max_timeout_arg,
        
        # Nodes
        robot_state_publisher_node,
        motor_driver_node,
        d455_launch,
        relay_controller_node,
        ekf_node,
        joy_node,
        teleop_twist_joy_muxed,
        teleop_twist_joy_direct,
        twist_mux_node,
        opencv_mapping_driver_node,
        mapping_progress_monitor_node,
        frontier_selector_node,
        exploration_supervisor_node,
        traveled_path_node,
        lidar_node,
        slam_toolbox_node,
        nav2_launch,
        rviz_node,
    ]

    if relay_button_node is not None:
        launch_items.append(relay_button_node)

    return LaunchDescription(launch_items)
