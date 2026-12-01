cmake_minimum_required(VERSION 3.5)
project(generic_motor_driver)

set(CMAKE_CXX_STANDARD 14)

add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(diagnostic_updater REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

include_directories(include)

add_executable(${PROJECT_NAME} src/generic_motor_driver.cpp)
ament_target_dependencies(${PROJECT_NAME}
  diagnostic_msgs
  diagnostic_updater
  geometry_msgs
  nav_msgs
  rclcpp
  rcl_interfaces
  sensor_msgs
  std_msgs
  std_srvs
  tf2_geometry_msgs
  tf2_ros
)

# Add relay controller executable
add_executable(relay_controller src/relay_controller.cpp)
ament_target_dependencies(relay_controller
  std_srvs
  rclcpp
  sensor_msgs
  std_msgs
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_lint_auto_find_test_dependencies()
  ament_add_pytest_test(test_relay_stop_pty test/test_relay_stop_pty.py TIMEOUT 60)
  ament_add_pytest_test(test_relay_watchdog test/test_relay_watchdog.py)
  ament_add_pytest_test(test_drive_authority test/test_drive_command_authority.py)
  ament_add_pytest_test(test_drive_stop_pty test/test_drive_stop_pty.py TIMEOUT 150)
  ament_add_pytest_test(test_encoder_startup test/test_encoder_startup.py TIMEOUT 90)
  ament_add_pytest_test(test_d455_navigation_cloud test/test_d455_navigation_cloud.py TIMEOUT 60)
  ament_add_pytest_test(test_wheel_covariance test/test_wheel_covariance.py TIMEOUT 60)
  ament_add_pytest_test(test_right_wall_follower test/test_right_wall_follower.py)
  ament_add_pytest_test(test_robot_geometry test/test_robot_geometry.py)
  ament_add_pytest_test(test_sensor_integration test/test_sensor_integration.py)
  ament_add_pytest_test(test_realsense_d455_launch test/test_realsense_d455_launch.py)
  ament_add_pytest_test(test_autonomy_twist_mux test/test_autonomy_twist_mux.py)
  ament_add_pytest_test(test_mapping_progress_monitor test/test_mapping_progress_monitor.py)
  ament_add_pytest_test(test_frontier_selector test/test_frontier_selector.py)
  ament_add_pytest_test(test_exploration_supervisor test/test_exploration_supervisor.py)
  ament_add_pytest_test(test_traveled_path_publisher test/test_traveled_path_publisher.py)
  ament_add_pytest_test(
    test_autonomous_exploration_launch
    test/test_autonomous_exploration_launch.py
  )
  ament_add_pytest_test(
    test_autonomous_exploration_sim_launch
    test/test_autonomous_exploration_sim_launch.py
  )
endif()

install(TARGETS ${PROJECT_NAME} relay_controller
  DESTINATION lib/${PROJECT_NAME}
)

install(FILES
  MPU6050_DUE_SETUP.md
  AUTONOMOUS_EXPLORATION.md
  DESTINATION share/${PROJECT_NAME}
)

# Install Python scripts
install(PROGRAMS
  scripts/d455_navigation_cloud.py
  scripts/coverage_cleaner.py
  scripts/opennav_coverage_executor.py
  scripts/drive_command_authority.py
  scripts/autonomy_twist_mux.py
  scripts/exploration_supervisor.py
  scripts/frontier_selector.py
  scripts/mapping_progress_monitor.py
  scripts/traveled_path_publisher.py
  scripts/opencv_hallway_mapping_driver.py
  scripts/opencv_wall_trace_demo.py
  scripts/kill_robot_stack.sh
  scripts/rotate_wheel_one_turn.py
  scripts/test_left_wheel_cmdvel.py
  scripts/drive_one_meter.py
  scripts/rotate_one_revolution.py
  scripts/monitor_cmd_vel.py
  scripts/monitor_nav_cmd_path.py
  scripts/analyze_cmd_vel_and_drift.py
  scripts/monitor_motor_speeds.py
  scripts/monitor_odom.py
  scripts/log_serial_communication.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
  FILES_MATCHING PATTERN "*.h"
  PATTERN ".svn" EXCLUDE
)

# Install launch files
install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
  FILES_MATCHING PATTERN "*.launch.py"
)

# Install URDF files
install(DIRECTORY urdf/
  DESTINATION share/${PROJECT_NAME}/urdf
  FILES_MATCHING PATTERN "*.urdf"
)

# Install RViz config files
install(DIRECTORY rviz/
  DESTINATION share/${PROJECT_NAME}/rviz
  FILES_MATCHING PATTERN "*.rviz"
)

# Install config files
install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
  FILES_MATCHING PATTERN "*.yaml" PATTERN "*.md"
)

# Install saved maps used by navigation/cleaning bringups.
install(DIRECTORY maps/
  DESTINATION share/${PROJECT_NAME}/maps
  FILES_MATCHING
    PATTERN "*.yaml"
    PATTERN "*.pgm"
    PATTERN "*.png"
)

# Install demo coverage paths used by cleaning preview/bringup defaults.
install(DIRECTORY demo_paths/
  DESTINATION share/${PROJECT_NAME}/demo_paths
  FILES_MATCHING PATTERN "*.csv"
)

# Install custom simulation worlds
install(DIRECTORY worlds/
  DESTINATION share/${PROJECT_NAME}/worlds
  FILES_MATCHING PATTERN "*.world"
)

ament_package()
