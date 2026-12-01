#!/usr/bin/env bash
set -eo pipefail
workspace_directory="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
source /opt/ros/humble/setup.bash
source "${workspace_directory}/install/setup.bash"
# Match the Robot Run Manager's ROS network settings.
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}
export ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-1}
exec ros2 launch generic_motor_driver realsense_d455.launch.py "$@"
