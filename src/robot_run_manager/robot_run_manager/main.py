# Copyright 2026 jjhollad
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import csv
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import re
import shlex
import shutil
import signal
import socket
import subprocess
import sys
import time
import uuid

from rcl_interfaces.srv import GetParameters, SetParametersAtomically
from rclpy.parameter import Parameter, parameter_value_to_python
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from geometry_msgs.msg import Twist
from std_srvs.srv import Empty, Trigger, SetBool
from std_msgs.msg import String
from PyQt5.QtCore import QProcess, QProcessEnvironment, QSettings, QTimer, Qt
from PyQt5.QtGui import QColor, QTextCursor
from PyQt5.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QDialog,
    QFileDialog,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QInputDialog,
    QLabel,
    QLineEdit,
    QMainWindow,
    QMessageBox,
    QPlainTextEdit,
    QPushButton,
    QScrollArea,
    QSlider,
    QSpinBox,
    QStatusBar,
    QTabWidget,
    QTreeWidget,
    QTreeWidgetItem,
    QVBoxLayout,
    QWidget,
)
import rclpy

from robot_run_manager.recording_logging import HEALTH_TOPIC, recording_topics, write_qos
from robot_run_manager.hardware_telemetry import HARDWARE_TOPIC, INVENTORY_TOPIC, pid_identity

from robot_run_manager.scan_health import (
    FILTER_PARAMETER_NAMES, filter_settings_errors, scan_checks,
)
from robot_run_manager.camera_level import CAMERA_ARGUMENTS, IMU_TOPIC, camera_in_use
from robot_run_manager.camera_level_widget import CameraLevelWidget
from robot_run_manager.lidar import LidarController
from robot_run_manager.behavior_tree import SupervisorTree


ACTION_GROUPS = {
    'Safety and system': [
        'Preflight Check',
        'Start Robot',
        'Stop Robot',
        'Start Xbox Teleop',
        'Stop Xbox Teleop',
        'Emergency Stop',
        'Kill ROS Processes',
        'Open RViz',
        'Open Gazebo',
    ],
    'Collect real runs': [
        'Start Recording',
        'Stop Recording',
        'Linear Calibration Test',
        'Analyze Linear Test',
        'Angular Calibration Test',
        'Analyze Angular Test',
        'Mark Goal',
        'Mark Collision',
        'Mark Near Miss',
        'Mark Intervention',
    ],
    'Mapping and simulation': [
        'Start Mapping',
        'Stop Mapping',
        'Save Map',
        'Start Autonomous Exploration',
        'Pause Exploration',
        'Resume Exploration',
        'Stop Autonomous Exploration',
        'Exploration E-Stop',
        'Clear Exploration E-Stop',
        'Start Demo Bringup',
        'Start Demo Loop',
        'Stop Demo Bringup',
        'Start Simulation',
        'Stop Simulation',
        'Replay Selected Run',
    ],
    'Data and code': [
        'Validate Selected Run',
        'Transfer Run',
        'Download Code',
        'Upload Code',
        'View Logs',
        'Flag & Open Logs',
        'Rebuild & Restart Manager',
        'Install Desktop Launcher',
    ],
}

ACTION_TOOLTIPS = {
    'Preflight Check': 'Check readiness, duplicate/orphan scan filters, scan publishers, and live filter settings.',
    'Start Robot': (
        'Start the guarded rectangular-robot motor, D455, joystick, and '
        'state-publisher stack.'
    ),
    'Stop Robot': 'Publish zero velocity and stop the GUI-managed real-robot stack.',
    'Start Xbox Teleop': (
        'Launch Xbox joystick input and teleop_twist_joy control for the '
        'running robot.'
    ),
    'Stop Xbox Teleop': (
        'Publish zero velocity and stop Xbox joystick teleoperation.'
    ),
    'Emergency Stop': 'Immediately publish repeated zero velocity and stop managed processes.',
    'Kill ROS Processes': 'Stop lidar motor and retain its driver to hold it stopped; force-kill other ROS stack processes.',
    'Open RViz': 'Open RViz for robot, sensor, map, and navigation visualization.',
    'Open Gazebo': 'Open or restore the Gazebo window for the active simulation server.',
    'Start Recording': 'Create a timestamped run and record configured ROS topics.',
    'Stop Recording': 'Cleanly finalize the active rosbag and run metadata.',
    'Linear Calibration Test': (
        'Choose a forward distance; balance individual encoder travel and disarm on completion.'
    ),
    'Analyze Linear Test': (
        'Analyze a selected run against an independently measured distance.'
    ),
    'Angular Calibration Test': (
        'Command 0.05 rad/s until odometry reports the 4.0 rad calibration target.'
    ),
    'Analyze Angular Test': (
        'Analyze a selected run against the 4.0 rad angular calibration target.'
    ),
    'Mark Goal': 'Timestamp a successful goal event in the active run.',
    'Mark Collision': 'Timestamp a collision event in the active run.',
    'Mark Near Miss': 'Timestamp a near-miss event in the active run.',
    'Mark Intervention': 'Timestamp an operator-intervention event in the active run.',
    'Start Mapping': 'Start supervised real-robot SLAM, Nav2, LiDAR, joystick, and RViz.',
    'Stop Mapping': 'Stop autonomous behavior, publish zero velocity, and stop real mapping.',
    'Save Map': 'Save the active SLAM occupancy map as YAML and PGM files.',
    'Start Autonomous Exploration': (
        'Start SLAM, right-wall mapping, progress checking, and Nav2 frontier '
        'exploration on the selected real robot or local simulation.'
    ),
    'Pause Exploration': 'Cancel autonomous motion while keeping the exploration stack available.',
    'Resume Exploration': 'Clear the paused state and resume with readiness checks.',
    'Stop Autonomous Exploration': (
        'Stop autonomous behavior, publish zero velocity, and close its complete stack.'
    ),
    'Exploration E-Stop': (
        'Latch the autonomous emergency stop and cancel wall-following and Nav2 motion.'
    ),
    'Clear Exploration E-Stop': (
        'Clear the autonomous stop; readiness checks run again before motion resumes.'
    ),
    'Start Demo Bringup': (
        'Start the real-robot demo stack: robot driver, D455, LiDAR, map, Nav2, '
        'RViz, Xbox teleop, and twist mux. The loop stays idle until started.'
    ),
    'Start Demo Loop': (
        'After setting the robot pose in RViz, send the FullSB center-loop CSV '
        'route to Nav2.'
    ),
    'Stop Demo Bringup': (
        'Stop the demo bringup stack, cancel motion, and publish zero velocity.'
    ),
    'Start Simulation': (
        'Start the corridor Gazebo world, rectangular robot, SLAM, Nav2, and RViz.'
    ),
    'Stop Simulation': 'Stop simulation, Gazebo window, replay, and autonomous behaviors.',
    'Replay Selected Run': 'Replay a selected rosbag on the isolated development ROS graph.',
    'Validate Selected Run': 'Validate files and create a summary, dataset split, and checksums.',
    'Transfer Run': 'Upload or download a run using resumable SSH/rsync transfer.',
    'Download Code': 'Pull code with Git fast-forward only; requires a clean working tree.',
    'Upload Code': 'Commit only this utility and .gitignore, then push to GitHub.',
    'View Logs': 'Open the workspace ROS build and runtime log directory.',
    'Flag & Open Logs': (
        'Add a timestamped identifier to the log index and open recent logs '
        'in a terminal reader.'
    ),
    'Rebuild & Restart Manager': (
        'Save settings, build the complete workspace in a terminal, and '
        'automatically relaunch this Manager with the new code.'
    ),
    'Install Desktop Launcher': 'Create or refresh the desktop icon and ROS startup wrapper.',
}

IMPLEMENTED_ACTIONS = {
    'Preflight Check',
    'Start Robot',
    'Stop Robot',
    'Start Xbox Teleop',
    'Stop Xbox Teleop',
    'Emergency Stop',
    'Kill ROS Processes',
    'Open RViz',
    'Open Gazebo',
    'Start Recording',
    'Stop Recording',
    'Linear Calibration Test',
    'Analyze Linear Test',
    'Angular Calibration Test',
    'Analyze Angular Test',
    'Mark Goal',
    'Mark Collision',
    'Mark Near Miss',
    'Mark Intervention',
    'Start Mapping',
    'Stop Mapping',
    'Save Map',
    'Start Simulation',
    'Stop Simulation',
    'Replay Selected Run',
    'Validate Selected Run',
    'Transfer Run',
    'Download Code',
    'Upload Code',
    'View Logs',
    'Flag & Open Logs',
    'Rebuild & Restart Manager',
    'Install Desktop Launcher',
    'Start Autonomous Exploration',
    'Pause Exploration',
    'Resume Exploration',
    'Stop Autonomous Exploration',
    'Exploration E-Stop',
    'Clear Exploration E-Stop',
    'Start Demo Bringup',
    'Start Demo Loop',
    'Stop Demo Bringup',
}

HIDDEN_SUPERVISOR_EXPLORATION_ACTIONS = {
    'Start Autonomous Exploration',
    'Pause Exploration',
    'Resume Exploration',
    'Stop Autonomous Exploration',
    'Exploration E-Stop',
    'Clear Exploration E-Stop',
}

RECORD_TOPICS = [
    '/drive/cmd_vel',
    '/drive/status',
    '/drive_authority/status',
    '/drive/emergency_stop',
    '/drive/stop_requests',
    '/cmd_vel_calibration',
    '/cmd_vel_joy',
    '/cmd_vel',
    '/motor_speeds',
    '/serial_tx',
    '/serial_rx',
    '/rosout',
    HEALTH_TOPIC,
    HARDWARE_TOPIC,
    INVENTORY_TOPIC,
    '/gazebo/model_states',
    '/gazebo_truth/model_states',
    '/gazebo/link_states',
    '/odom',
    '/wheel/odometry',
    # D455 perception and raw motion data for replay and calibration analysis.
    '/camera/d455/color/image_raw',
    '/camera/d455/depth/image_rect_raw',
    '/camera/d455/depth/color/points',
    '/camera/d455/aligned_depth_to_color/image_raw',
    '/camera/d455/aligned_depth_to_color/camera_info',
    '/camera/d455/gyro/sample',
    '/camera/d455/accel/sample',
    '/camera/d455/gyro/imu_info',
    '/camera/d455/accel/imu_info',
    '/camera/d455/imu',
    '/camera/d455/depth/camera_info',
    '/camera/d455/color/camera_info',
    '/imu/data_raw',
    '/imu/data',
    '/diagnostics',
    '/diagnostics_agg',
    '/parameter_events',
    '/battery_state',
    '/plan',
    '/local_plan',
    '/transformed_global_plan',
    '/trajectories',
    '/optimal_trajectory',
    '/robot_global_trace',
    '/wall_alignment_path',
    '/scan',
    '/scan_raw',
    '/scan_clear',
    '/clock',
    '/tf',
    '/tf_static',
    '/joint_states',
    '/amcl_pose',
    '/particle_cloud',
    '/initialpose',
    '/map',
    '/relay_status',
    '/cmd_vel_navigation',
    '/cmd_vel_behaviors',
    '/cmd_vel_wall',
    '/cmd_vel_opencv_mapping',
    '/cmd_vel_joy',
    '/cmd_vel_nav',
    '/cmd_vel_smoothed',
    '/wall_tracing_active',
    '/navigate_to_pose/_action/status',
    '/navigate_to_pose/_action/feedback',
    '/navigate_to_pose/_action/result',
    '/compute_path_to_pose/_action/result',
    '/follow_path/_action/status',
    '/follow_path/_action/feedback',
    '/follow_path/_action/result',
    '/spin/_action/result',
    '/backup/_action/result',
    '/wait/_action/result',
    '/behavior_tree_log',
    '/controller_server/FollowPath/evaluation',
    '/controller_server/FollowPath/trajectory_cloud',
    '/controller_server/FollowPath/cost_cloud',
    '/controller_server/FollowPath/transformed_global_plan',
    '/local_costmap/costmap',
    '/local_costmap/costmap_updates',
    '/local_costmap/costmap_raw',
    '/local_costmap/published_footprint',
    '/global_costmap/costmap',
    '/global_costmap/costmap_raw',
    '/global_costmap/published_footprint',
    '/chassis_contacts',
    '/front_caster_contacts',
    '/left_rear_wheel_contacts',
    '/right_rear_wheel_contacts',
    '/physical_contact',
    '/contact_event',
    '/wall_behavior_state',
    '/frontier_handoff_requested',
    '/frontier_navigation_complete',
    '/exploration_coordination_state',
    '/opencv_hallway_mapping_driver/status',
    '/mapping_progress_monitor/status',
    '/frontier_selector/status',
    '/exploration_supervisor/status',
]

TUNING_VARIABLES = {
    'target_wall_distance': (
        'Minimum wall clearance', 'Wall follower', 0.10, 1.50, 1.00, 2,
        'Minimum distance from the closest part of the robot footprint to the '
        'right wall. Angled front and rear corners are included.'
    ),
    'inside_corner_front_clearance': (
        'Inside-corner front clearance', 'Wall follower',
        0.40, 2.00, 1.00, 2,
        'Closest forward-footprint distance from the wall ahead at which the '
        'inside-corner left turn begins.'
    ),
    'linear_speed': (
        'Wall speed', 'Wall follower', 0.05, 0.40, 0.28, 2,
        'Forward speed after Nav2 hands control to direct wall following.'
    ),
    'nav2_wall_follow_distance': (
        'Nav2 straight lead-in', 'Wall follower', 1.0, 6.0, 3.0, 1,
        'Distance Nav2 follows the fitted wall line before wall control takes over.'
    ),
    'wall_fit_inlier_distance': (
        'LiDAR line tolerance', 'Wall follower', 0.03, 0.25, 0.10, 2,
        'Maximum point-to-line error accepted by the robust wall fit.'
    ),
    'minimum_handoff_wall_length': (
        'Minimum handoff wall', 'Wall follower', 5.0, 10.0, 5.0, 1,
        'Minimum continuous LiDAR-fitted wall length required before wall '
        'following may take control from the global planner.'
    ),
    'global_planning_cooldown': (
        'Behavior handoff timeout', 'Behavior coordination',
        5.0, 600.0, 300.0, 1,
        'Maximum seconds allowed for the OpenCV planner to reach the nearest '
        'frontier after wall following stalls. Wall following resumes when '
        'the frontier is reached; this timeout is only the fallback.'
    ),
    'dead_end_priority_multiplier': (
        'Dead-end exit priority', 'Behavior coordination',
        0.0, 3.0, 1.2, 1,
        'Multiplies measured corridor-entry distance to reserve wall-follower '
        'control while turning around and tracing back out. Zero disables it.'
    ),
    'heading_gain': (
        'Wall heading correction', 'Wall tracing', 0.1, 4.0, 1.4, 2,
        'How strongly the robot turns to become parallel with the fitted wall.'
    ),
    'distance_gain': (
        'Wall distance correction', 'Wall tracing', 0.1, 3.0, 0.9, 2,
        'How strongly the robot steers toward or away from the target wall offset.'
    ),
    'turn_speed': (
        'Inside-corner turn speed', 'Corner handling', 0.10, 0.80, 0.45, 2,
        'Counterclockwise angular speed used at blocked inside corners and dead ends.'
    ),
    'front_stop_distance': (
        'Front body clearance', 'Corner handling', 0.10, 2.00, 0.50, 2,
        'Minimum distance from the closest footprint point to a front wall '
        'before straight tracing changes into an inside-corner turn.'
    ),
    'wall_timeout': (
        'Lost-wall memory', 'Behavior coordination', 0.2, 20.0, 10.0, 1,
        'How long the last valid right wall remains trusted before lost-wall search.'
    ),
    'wall_fit_max_range': (
        'Wall fitting range', 'Wall tracing', 2.0, 12.0, 8.0, 1,
        'Maximum LiDAR range included when fitting a right-side wall.'
    ),
    'wall_fit_minimum_span': (
        'Minimum fitted span', 'Wall tracing', 0.3, 3.0, 0.8, 1,
        'Shortest supported straight surface accepted as a wall.'
    ),
    'outside_corner_loss_margin': (
        'Right-edge loss margin', 'Corner handling', 0.20, 1.50, 0.65, 2,
        'Extra distance beyond the target offset that declares the direct-right wall absent.'
    ),
    'outside_corner_confirmation_time': (
        'Corner confirmation time', 'Corner handling', 0.10, 2.00, 0.35, 2,
        'How long the right wall must remain absent before committing to a corner.'
    ),
    'outside_corner_turn_angle': (
        '90° turn target', 'Corner handling', 1.20, 1.90, 1.57, 2,
        'Clockwise odometry angle required for the normal outside-corner quarter-turn.'
    ),
    'outside_corner_linear_speed': (
        'Corner arc speed', 'Corner handling', 0.00, 0.20, 0.07, 2,
        'Forward speed during a clockwise outside-corner arc; zero turns in place.'
    ),
    'outside_corner_turn_speed': (
        'Outside-corner turn speed', 'Corner handling', 0.10, 0.80, 0.38, 2,
        'Clockwise angular speed during right-corner and wall-reacquisition maneuvers.'
    ),
    'outside_corner_timeout': (
        'Corner maneuver timeout', 'Corner handling', 2.0, 20.0, 8.0, 1,
        'Maximum time allowed for a corner maneuver before entering reacquisition.'
    ),
    'revisited_right_turn_radius': (
        'Prior-path detection radius', 'Corner handling', 0.3, 3.0, 1.25, 2,
        'Distance from an older trace that marks an approach as previously traveled.'
    ),
    'revisited_right_turn_minimum_age': (
        'Prior-path minimum age', 'Corner handling', 5.0, 180.0, 20.0, 1,
        'Trace age required before it can activate right-turn preference.'
    ),
    'revisited_right_turn_clearance': (
        'Open-right body clearance', 'Corner handling', 0.1, 3.0, 0.50, 2,
        'Required clearance from the closest footprint point before preferring '
        'a revisited-path right turn.'
    ),
    'right_turn_commitment_time': (
        'Right-turn commitment', 'Corner handling', 0.2, 8.0, 2.0, 1,
        'Time after a clockwise turn when ordinary inside-left steering is suppressed.'
    ),
    'emergency_front_distance': (
        'Emergency body clearance', 'Corner handling', 0.05, 0.9, 0.15, 2,
        'Closest footprint-to-wall distance that overrides right-turn '
        'preference to prevent collision.'
    ),
    'handoff_heading_tolerance': (
        'Handoff heading tolerance', 'Behavior coordination', 0.05, 0.60, 0.17, 2,
        'Maximum wall-parallel heading error allowed when Nav2 hands off control.'
    ),
    'handoff_distance_tolerance': (
        'Handoff distance tolerance', 'Behavior coordination', 0.05, 0.60, 0.20, 2,
        'Maximum wall-offset error allowed when Nav2 hands off control.'
    ),
    'alignment_settle_time': (
        'Alignment settle time', 'Behavior coordination', 0.1, 3.0, 0.75, 2,
        'Stationary time before submitting the fitted straight wall-alignment route.'
    ),
    'alignment_escape_clearance': (
        'Pre-Nav2 escape clearance', 'Behavior coordination',
        0.10, 0.60, 0.20, 2,
        'Minimum closest-body wall clearance required before Nav2 alignment. '
        'Below it, direct control rotates away because Nav2 correctly rejects '
        'a padded footprint that already overlaps its costmap.'
    ),
    'exploration_evaluation_period': (
        'Wall discovery evaluation', 'Behavior coordination', 5.0, 120.0, 25.0, 1,
        'Time window used to judge whether wall following is still discovering map area.'
    ),
    'minimum_free_area_gain': (
        'Minimum wall discovery gain', 'Behavior coordination', 0.0, 10.0, 1.5, 1,
        'New free square metres required during a wall-tracing evaluation window.'
    ),
    'loop_return_radius': (
        'Repeated-location radius', 'Behavior coordination', 0.2, 3.0, 1.0, 1,
        'Distance that counts as returning to an already traced location.'
    ),
    'loop_minimum_age': (
        'Repeated-location minimum age', 'Behavior coordination', 5.0, 180.0, 30.0, 1,
        'Minimum age of a prior trace point before it can trigger a planner handoff.'
    ),
    'retrace_radius': (
        'Traveled-path match radius', 'Behavior coordination',
        0.10, 2.00, 0.60, 2,
        'Maximum distance from an older recorded track for a current track '
        'sample to count as previously traveled.'
    ),
    'retrace_minimum_age': (
        'Traveled-path minimum age', 'Behavior coordination',
        5.0, 300.0, 20.0, 1,
        'How old a track sample must be before it can prove that the robot is '
        'repeating a route rather than extending its current pass.'
    ),
    'retrace_minimum_length': (
        'Traveled-path check length', 'Behavior coordination',
        0.5, 10.0, 2.0, 1,
        'Length of the robot current track compared with older travel. Larger '
        'values avoid switching at a single crossing.'
    ),
    'retrace_overlap_ratio': (
        'Traveled-path overlap', 'Behavior coordination',
        0.10, 1.00, 0.70, 2,
        'Fraction of current-track samples that must match older travel before '
        'requesting the nearest-frontier global path.'
    ),
    'dead_end_minimum_depth': (
        'Minimum dead-end depth', 'Corner handling', 0.2, 5.0, 1.0, 1,
        'Minimum corridor travel before dead-end exit priority can activate.'
    ),
    'dead_end_side_max_distance': (
        'Dead-end side-wall range', 'Corner handling', 1.0, 8.0, 4.0, 1,
        'Maximum side range used to confirm that the blocked front is a corridor dead end.'
    ),
    'information_weight': (
        'Unknown-space reward', 'Global frontier planner', 0.0, 10.0, 4.0, 1,
        'Reward per square metre of unknown space visible at a frontier.'
    ),
    'frontier_bonus': (
        'Frontier bonus', 'Global frontier planner', 0.0, 20.0, 6.0, 1,
        'Fixed reward for choosing a reachable frontier instead of open-space travel.'
    ),
    'revisit_weight': (
        'Revisited-route penalty', 'Global frontier planner', 0.0, 10.0, 3.0, 1,
        'Penalty for each planned metre overlapping previously traveled territory.'
    ),
    'visited_radius': (
        'Visited corridor radius', 'Global frontier planner', 0.20, 2.00, 0.75, 2,
        'Radius around recorded travel that counts as already visited.'
    ),
    'travel_weight': (
        'Route-length penalty', 'Global frontier planner', 0.0, 2.0, 0.20, 2,
        'General cost for distant goals, independent of whether the route is new.'
    ),
    'forward_weight': (
        'Forward preference', 'Global frontier planner', 0.0, 8.0, 2.0, 1,
        'Reward for frontiers already aligned with the robot heading.'
    ),
    'reverse_penalty': (
        'Rear-goal penalty', 'Global frontier planner', 0.0, 15.0, 6.0, 1,
        'Discourages turning toward goals behind the robot when forward options exist.'
    ),
    'clearance_weight': (
        'Obstacle-clearance reward', 'Global frontier planner', 0.0, 12.0, 5.0, 1,
        'Makes A* favor route cells farther from obstacles; high values can add detours.'
    ),
    'route_extension_period': (
        'Path extension interval', 'Global frontier planner', 1.0, 15.0, 3.0, 1,
        'Minimum seconds of stable Nav2 motion before a route near its tail is '
        'extended toward the next frontier. Lower values update more often.'
    ),
    'wall_transit_weight': (
        'Mapped-area wall preference', 'Global frontier planner', 0.0, 10.0, 4.0, 1,
        'Strength of the safe wall-offset preference when every frontier route '
        'must cross previously traveled space.'
    ),
    'unavoidable_route_horizon': (
        'Unavoidable transit horizon', 'Global frontier planner',
        10.0, 40.0, 25.0, 1,
        'Maximum wall-biased route length prepared through mapped space before '
        'rolling extension continues toward the frontier.'
    ),
    'progress_timeout': (
        'Segment completion timeout', 'Global frontier planner',
        5.0, 120.0, 20.0, 1,
        'Seconds Nav2 may take to make 0.25 m of significant route progress '
        'before the segment is considered stalled and recovery begins.'
    ),
    'discovery_progress_timeout': (
        'Map discovery timeout', 'Global frontier planner',
        10.0, 180.0, 30.0, 1,
        'Seconds Nav2 may follow a route without adding at least 1.0 m² of '
        'new free map before switching to a more productive frontier.'
    ),
    'robot_clearance': (
        'Robot route body clearance', 'Path geometry', 0.05, 1.20, 0.10, 2,
        'Minimum obstacle distance from any outside footprint point along '
        'OpenCV routes. The robot radius is added automatically.'
    ),
    'goal_clearance': (
        'Frontier goal body clearance', 'Path geometry', 0.05, 1.50, 0.15, 2,
        'Minimum obstacle distance from any outside footprint point at a '
        'frontier goal. The robot radius is added automatically.'
    ),
    'waypoint_spacing': (
        'Waypoint spacing', 'Path geometry', 0.20, 2.00, 0.75, 2,
        'Distance between poses sent to NavigateThroughPoses; smaller is denser.'
    ),
    'minimum_frontier_size': (
        'Minimum frontier size', 'Frontier selection', 0.10, 3.00, 0.50, 2,
        'Reject frontier groups shorter than this approximate map distance.'
    ),
    'minimum_goal_distance': (
        'Preferred goal distance', 'Frontier selection', 0.50, 6.00, 1.80, 2,
        'Preferred minimum distance to a frontier goal before fallback is used.'
    ),
    'minimum_route_length': (
        'Preferred route length', 'Path geometry', 0.50, 8.00, 2.00, 2,
        'Preferred minimum usable A* route length.'
    ),
    'fallback_goal_distance': (
        'Fallback goal distance', 'Frontier selection', 0.20, 3.00, 0.80, 2,
        'Shorter goal-distance requirement used when the map is still small.'
    ),
    'fallback_route_length': (
        'Fallback route length', 'Path geometry', 0.10, 2.00, 0.35, 2,
        'Shortest route accepted when no preferred-length route is available.'
    ),
    'route_horizon': (
        'Normal route horizon', 'Path geometry', 2.0, 30.0, 10.0, 1,
        'Maximum normal route length sent to Nav2 before rolling extension.'
    ),
    'planning_period': (
        'Planner evaluation period', 'Replanning and recovery',
        0.20, 5.00, 2.00, 2,
        'Seconds between frontier evaluations while the planner is available.'
    ),
    'preview_planning_period': (
        'Prepared-route refresh', 'Replanning and recovery',
        0.20, 3.00, 0.50, 2,
        'Seconds between preemptive global-route calculations while wall '
        'following owns motion. Lower values make handoff routes fresher.'
    ),
    'preview_maximum_age': (
        'Prepared-route maximum age', 'Replanning and recovery',
        0.30, 5.00, 1.25, 2,
        'Oldest cached global route that may be dispatched immediately when '
        'wall following yields; older routes are recalculated.'
    ),
    'maximum_route_poses': (
        'Maximum route poses', 'Path geometry', 5, 100, 40, 0,
        'Maximum number of poses retained in one NavigateThroughPoses goal.'
    ),
    'wall_heading_radius': (
        'Wall heading-fit radius', 'Path geometry', 0.30, 4.00, 1.50, 2,
        'Map radius used to fit nearby walls when orienting route poses.'
    ),
    'rolling_replan_poses': (
        'Route-tail pose trigger', 'Replanning and recovery', 0, 12, 4, 0,
        'Begin route extension when this many poses remain; zero disables it.'
    ),
    'rolling_replan_distance': (
        'Route-tail distance trigger', 'Replanning and recovery',
        0.5, 10.0, 4.0, 1,
        'Route extension also requires being within this distance of the tail.'
    ),
    'visit_record_spacing': (
        'Travel-history spacing', 'Novelty and mapped transit',
        0.05, 1.00, 0.25, 2,
        'Distance moved before another visited-location sample is recorded.'
    ),
    'unavoidable_transit_threshold': (
        'Unavoidable revisit threshold', 'Novelty and mapped transit',
        0.2, 5.0, 1.0, 1,
        'Minimum shared revisit distance that activates penalty-free wall transit.'
    ),
    'continuity_weight': (
        'Goal continuity weight', 'Frontier selection', 0.0, 5.0, 0.8, 1,
        'Discourages large jumps away from the current frontier target.'
    ),
    'frontier_lateral_penalty': (
        'Frontier lateral penalty', 'Frontier selection', 0.0, 5.0, 0.4, 1,
        'Penalizes frontier cells far to the side of the current heading.'
    ),
    'corridor_lookahead': (
        'Map corridor lookahead', 'Corridor planning', 1.0, 15.0, 6.0, 1,
        'Forward distance searched for a mapped corridor-center goal.'
    ),
    'corridor_half_width': (
        'Corridor search half-width', 'Corridor planning', 1.0, 10.0, 4.0, 1,
        'Lateral half-width of the mapped corridor search region.'
    ),
    'minimum_corridor_width': (
        'Minimum corridor width', 'Corridor planning', 0.8, 5.0, 1.2, 1,
        'Reject inferred corridors narrower than this safe width. The wall '
        'follower also places a virtual wall across narrower entrances.'
    ),
    'narrow_corridor_confirmation_time': (
        'Narrow-corridor confirmation', 'Corridor planning',
        0.0, 2.0, 0.3, 2,
        'Time that two adjacent LiDAR width measurements must remain below '
        'the minimum before the entrance becomes a virtual wall.'
    ),
    'significant_progress': (
        'Progress segment distance', 'Replanning and recovery',
        0.05, 1.00, 0.25, 2,
        'Distance Nav2 must advance to reset the segment completion timer.'
    ),
    'minimum_discovery_area_gain': (
        'Minimum discovery gain', 'Replanning and recovery',
        0.1, 10.0, 1.0, 1,
        'Square metres of new free map required to reset the discovery timer.'
    ),
    'stuck_radius': (
        'Stuck-region radius', 'Replanning and recovery', 0.5, 5.0, 2.0, 1,
        'Radius used to decide whether the robot remained in one physical region.'
    ),
    'stuck_timeout': (
        'Physical stuck timeout', 'Replanning and recovery',
        15.0, 300.0, 120.0, 1,
        'Time inside the stuck-region radius before backup recovery is allowed.'
    ),
    'recovery_backup_distance': (
        'Recovery backup distance', 'Replanning and recovery',
        0.2, 4.0, 2.14, 2,
        'Collision-checked Nav2 backup distance used only as the final '
        'recovery after contact, a prolonged stall, and failed replans.'
    ),
    'backup_replan_attempts': (
        'Replans before backup', 'Replanning and recovery',
        1, 8, 2, 0,
        'Number of failed least-explored global recovery routes required '
        'before physical-contact backup is allowed.'
    ),
    'slam_map_update_interval': (
        'Map refresh interval', 'SLAM mapping', 0.20, 5.00, 1.00, 2,
        'Seconds between published occupancy-map updates; lower is faster but uses more CPU.'
    ),
    'slam_resolution': (
        'Map resolution', 'SLAM mapping', 0.03, 0.10, 0.05, 2,
        'Map cell size in metres; smaller cells look sharper and cost more computation.'
    ),
    'slam_minimum_travel_distance': (
        'Scan travel distance', 'SLAM mapping', 0.05, 1.00, 0.05, 2,
        'Minimum robot translation before SLAM processes another scan.'
    ),
    'slam_minimum_travel_heading': (
        'Scan heading change', 'SLAM mapping', 0.02, 0.80, 0.10, 2,
        'Minimum rotation in radians before SLAM processes another scan.'
    ),
    'slam_scan_buffer_size': (
        'Scan buffer size', 'SLAM mapping', 5, 50, 10, 0,
        'Recent scans retained for matching; larger improves context but costs memory and CPU.'
    ),
    'slam_scan_buffer_distance': (
        'Scan buffer distance', 'SLAM mapping', 3.0, 20.0, 8.0, 1,
        'Maximum travel distance represented by scans retained in the matching buffer.'
    ),
    'slam_link_match_response': (
        'Fine link-match threshold', 'SLAM mapping', 0.05, 0.80, 0.20, 2,
        'Minimum fine scan-match confidence; lower accepts more matches and more risk.'
    ),
    'slam_link_scan_distance': (
        'Link scan distance', 'SLAM mapping', 0.5, 5.0, 2.0, 1,
        'Maximum distance between scans considered for local pose-graph links.'
    ),
    'slam_loop_search_distance': (
        'Loop search distance', 'SLAM mapping', 1.0, 12.0, 3.0, 1,
        'Radius searched for loop closures; larger corrects longer loops at greater cost.'
    ),
}

LOCALIZATION_PROFILE_VERSION = 3
LOCALIZATION_PROFILE_VALUES = {
    'planning_period': 2.0,
    'slam_map_update_interval': 1.0,
    'slam_minimum_travel_distance': 0.05,
    'slam_scan_buffer_size': 10,
    'slam_scan_buffer_distance': 8.0,
    'slam_link_match_response': 0.20,
    'slam_loop_search_distance': 3.0,
    # Version 2 changes these values from base-origin distance to actual
    # outside-footprint clearance; migrate the old radius-like defaults.
    'robot_clearance': 0.10,
    'goal_clearance': 0.15,
    # Version 3 preserves the physical gaps of settings that formerly meant
    # LiDAR/base-origin range but now correctly mean outside-body clearance.
    'target_wall_distance': 0.60,
    'front_stop_distance': 0.50,
    'revisited_right_turn_clearance': 0.50,
    'emergency_front_distance': 0.15,
}


def find_workspace():
    """Find the source workspace without assuming the same home directory."""
    candidates = []
    configured = os.environ.get('ROBOT_WORKSPACE')
    if configured:
        candidates.append(Path(configured).expanduser())
    current = Path.cwd()
    candidates.extend([current, *current.parents, Path.home() / 'test_ws'])
    for candidate in candidates:
        package = candidate / 'src' / 'robot_run_manager' / 'package.xml'
        if package.is_file():
            return candidate.resolve()
    return Path.home() / 'test_ws'


def default_runs_dir():
    """Return local run storage, with an explicit external-data override."""
    configured = os.environ.get('ROBOT_RUNS_DIR')
    if configured:
        return Path(configured).expanduser().resolve()
    return (find_workspace() / 'runs').resolve()


def find_autonomy_workspace(manager_workspace):
    """Find the workspace containing the dedicated exploration launch."""
    configured = os.environ.get('BIGSWEEP_WORKSPACE')
    candidates = [
        Path(configured).expanduser() if configured else None,
        manager_workspace,
        Path.home() / 'BigSweepLogic',
    ]
    relative_launch = (
        Path('src/create_robot/create_driver/launch')
        / 'autonomous_exploration.launch.py'
    )
    for candidate in candidates:
        if candidate is not None and (candidate / relative_launch).is_file():
            return candidate.resolve()
    return None


def replay_rviz_config(workspace):
    """Return the RViz config used to inspect recorded simulation runs."""
    return workspace / 'src' / 'create2_demo' / 'rviz' / 'wandering_mapping.rviz'


def replay_robot_description_xacro(workspace, run_directory):
    """Return the best robot xacro available for replay visualization."""
    captured = run_directory / 'calibration' / 'robot.urdf.xacro'
    if captured.is_file():
        return captured
    workspace_copy = (
        workspace / 'src' / 'create_robot' / 'create_description'
        / 'urdf' / 'rectangular_robot.urdf.xacro'
    )
    if workspace_copy.is_file():
        return workspace_copy
    demo_copy = (
        workspace / 'src' / 'create2_demo' / 'urdf'
        / 'rectangular_robot.urdf.xacro'
    )
    if demo_copy.is_file():
        return demo_copy
    return None


def replay_robot_description_command(xacro_path):
    """Build the shell command that publishes robot_description for replay."""
    quoted_xacro = shlex.quote(str(xacro_path))
    return (
        f'set -e; urdf="$(mktemp --suffix=.urdf)"; '
        f'trap \'rm -f "$urdf"\' EXIT; xacro {quoted_xacro} > "$urdf"; '
        'exec ros2 run robot_state_publisher robot_state_publisher '
        '"$urdf" --ros-args -p use_sim_time:=true'
    )


def replay_qos_overrides_text():
    """Return rosbag playback QoS overrides for visual replay topics."""
    topics = [
        '/scan',
        '/scan_raw',
        '/scan_clear',
    ]
    profile = (
        '  reliability: reliable\n'
        '  durability: volatile\n'
        '  history: keep_last\n'
        '  depth: 10\n'
    )
    return ''.join(f'{topic}:\n{profile}' for topic in topics)


def bag_records_clock(bag_directory):
    """Return whether the bag metadata lists a recorded /clock topic."""
    metadata = bag_directory / 'metadata.yaml'
    if not metadata.is_file():
        return False
    return re.search(
        r'^\s*name:\s*/clock\s*$',
        metadata.read_text(encoding='utf-8', errors='replace'),
        re.MULTILINE,
    ) is not None


def replay_bag_arguments(bag_directory, qos_overrides):
    """Build rosbag play arguments without duplicating recorded /clock."""
    arguments = [
        'bag',
        'play',
        str(bag_directory),
    ]
    if not bag_records_clock(bag_directory):
        arguments.append('--clock')
    arguments.extend([
        '--qos-profile-overrides-path',
        str(qos_overrides),
    ])
    # Recorded control traffic is evidence, never a live drive source.
    control_topics = (
        '/drive/cmd_vel', '/drive/status', '/drive_authority/status', '/drive/emergency_stop', '/drive/stop_requests',
        '/cmd_vel', '/cmd_vel_joy', '/cmd_vel_calibration', '/cmd_vel_navigation',
        '/cmd_vel_behaviors', '/cmd_vel_opencv_mapping', '/cmd_vel_muxed',
        '/geometry/cmd_vel_request', '/geometry/checked_cmd_vel', '/velocity_safety/emergency_stop',
        '/relay1', '/relay2', '/relay3', '/relay4', '/relay_all', '/relay_command',
    )
    arguments.append('--remap')
    arguments.extend(topic + ':=/replay' + topic for topic in control_topics)
    return arguments


def navigate_to_pose_server_ready_command():
    """Return a shell command that succeeds only when a server is available."""
    return (
        "ros2 action info /navigate_to_pose 2>/dev/null "
        "| grep -Eq '^Action servers: [1-9][0-9]*$'"
    )


class RunManagerWindow(QMainWindow):
    """Run-manager window with initial safety and process controls."""

    def __init__(self, ros_node):
        super().__init__()
        self.ros_node = ros_node
        # Legacy /cmd_vel is simulation-only. Physical drive accepts only the authority's stamped output.
        self.cmd_vel_publisher = ros_node.create_publisher(Twist, '/cmd_vel', 10)
        stop_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.drive_stop_publisher = ros_node.create_publisher(String, '/drive/stop_requests', stop_qos)
        self.drive_stop_source = 'gui-' + uuid.uuid4().hex
        self.drive_stop_sequence = 0
        self.drive_stop_asserted = False
        self.drive_stop_sent_at = -float('inf')
        self.drive_state = None
        self.drive_state_received = -float('inf')
        self.drive_clients = {}
        self.drive_status_subscription = ros_node.create_subscription(
            String, '/drive_authority/status', self._drive_status_callback, 1)
        self.workspace = find_workspace()
        os.environ.setdefault(
            'ROBOT_RUN_MANAGER_ACTIVE_NAV2_PARAMS',
            str(self.workspace / 'run_manager_active_nav2_params.yaml'),
        )
        self.runs_dir = default_runs_dir()
        self.autonomy_workspace = find_autonomy_workspace(self.workspace)
        self.processes = {}
        self.buttons = {}
        self.scan_preflight_future = None
        self.scan_preflight_client = None
        self.preflight_passed = False
        self.stop_publish_count = 0
        self.active_run = None
        self.run_metadata = None
        self.close_pending = False
        self.combined_wall_mapping = False
        self.settings = QSettings('test_ws', 'Robot Run Manager')
        self._apply_settings_migrations()
        self.config_sliders = {}
        self.config_value_labels = {}
        self.wall_behavior_state = 'inactive'
        self.coordination_state = 'FRONTIER_NAVIGATION'
        self.exploration_state = 'STOPPED'
        self.exploration_paused = False
        self.exploration_emergency_stopped = False
        self.wall_state_subscription = ros_node.create_subscription(
            String, '/wall_behavior_state', self._wall_state_changed, 10
        )
        self.coordination_state_subscription = ros_node.create_subscription(
            String, '/exploration_coordination_state',
            self._coordination_state_changed, 10
        )
        self.exploration_status_subscription = ros_node.create_subscription(
            String,
            '/exploration_supervisor/status',
            self._exploration_status_changed,
            10,
        )

        self.stop_timer = QTimer(self)
        self.stop_timer.setInterval(50)
        self.stop_timer.timeout.connect(self._publish_stop)

        self.supervisor_tree = SupervisorTree(
            ros_node, self._supervisor_state
        )
        self.behavior_tree_items = {}

        self.setWindowTitle('Robot Run Manager')
        self.lidar_pending = {}
        self._build_ui()
        self.lidar = LidarController(ros_node)
        self.lidar_pending = {}
        self.lidar_kill_pending = False
        self.lidar_kill_hold = False
        self.lidar_auto_attempted = False
        self.lidar_closing = False
        self.lidar_close_ready = False
        self.lidar_label = QLabel('LiDAR: UNMANAGED')
        self.lidar_always = QCheckBox('LiDAR always awake')
        self.lidar_always.setChecked(self.settings.value('lidar/always_awake', False, type=bool))
        self.lidar_timeout = QSpinBox()
        self.lidar_timeout.setRange(5, 3600)
        self.lidar_timeout.setSuffix(' s idle')
        self.lidar_timeout.setValue(self.settings.value('lidar/idle_timeout', 60, type=int))
        self.lidar_always.toggled.connect(lambda value: self.settings.setValue('lidar/always_awake', value))
        self.lidar_timeout.valueChanged.connect(lambda value: self.settings.setValue('lidar/idle_timeout', value))
        self.statusBar().addPermanentWidget(self.lidar_label)
        self.statusBar().addPermanentWidget(self.lidar_timeout)
        self.statusBar().addPermanentWidget(self.lidar_always)
        self._fit_initial_window()
        self.ros_spin_timer = QTimer(self)
        self.ros_spin_timer.setInterval(20)
        self.ros_spin_timer.timeout.connect(self._spin_ros_once)
        self.ros_spin_timer.start()
        self.behavior_tree_timer = QTimer(self)
        self.behavior_tree_timer.setInterval(500)
        self.behavior_tree_timer.timeout.connect(self._tick_behavior_tree)
        self.behavior_tree_timer.start()
        self._tick_behavior_tree()
        self._update_controls()

    def _fit_initial_window(self):
        """Fit the first window size inside a 1080p desktop work area."""
        screen = QApplication.primaryScreen()
        if screen is None:
            self.resize(1600, 900)
            self.setMinimumSize(900, 650)
            return
        geometry = screen.availableGeometry()
        width = min(1600, max(900, geometry.width() - 80))
        height = min(900, max(650, geometry.height() - 80))
        width = min(width, geometry.width())
        height = min(height, geometry.height())
        self.resize(width, height)
        self.setMinimumSize(min(900, width), min(650, height))
        self.move(
            geometry.x() + max(0, (geometry.width() - width) // 2),
            geometry.y() + max(0, (geometry.height() - height) // 2),
        )

    def _apply_settings_migrations(self):
        """Apply one-time safer defaults to existing desktop settings."""
        if not self.settings.value('configuration/scan_travel_005_applied', False, type=bool):
            self.settings.setValue('tuning/slam_minimum_travel_distance', 0.05)
            self.settings.setValue('configuration/scan_travel_005_applied', True)
            self.settings.sync()
        current = self.settings.value(
            'configuration/localization_profile_version', 0, type=int
        )
        if current >= LOCALIZATION_PROFILE_VERSION:
            return
        for key, value in LOCALIZATION_PROFILE_VALUES.items():
            self.settings.setValue(f'tuning/{key}', value)
        self.settings.setValue(
            'configuration/localization_profile_version',
            LOCALIZATION_PROFILE_VERSION,
        )
        self.settings.sync()

    def _build_ui(self):
        root = QWidget()
        root_layout = QVBoxLayout(root)
        tabs = QTabWidget()
        operations_scroll = QScrollArea()
        operations_scroll.setWidgetResizable(True)
        operations_scroll.setWidget(root)
        tabs.addTab(operations_scroll, 'Operations')

        title = QLabel('Robot Run Manager')
        title.setAlignment(Qt.AlignCenter)
        title.setStyleSheet('font-size: 24px; font-weight: bold;')
        root_layout.addWidget(title)
        root_layout.addWidget(self._build_drive_controls())

        role_layout = QGridLayout()
        role_layout.addWidget(QLabel('This machine:'), 0, 0)
        self.role_selector = QComboBox()
        self.role_selector.addItems([
            'Select machine...', 'Real robot', 'Development / simulation'
        ])
        self.role_selector.currentIndexChanged.connect(self._role_changed)
        role_layout.addWidget(self.role_selector, 0, 1)
        self.gazebo_gui_switch = QCheckBox('Show Gazebo GUI')
        self.gazebo_gui_switch.setToolTip(
            'Checked: open the Gazebo 3D window with the simulation. '
            'Unchecked: run only the Gazebo server to reduce CPU/GPU use.'
        )
        self.gazebo_gui_switch.setChecked(
            self.settings.value('simulation/show_gazebo_gui', True, type=bool)
        )
        self.gazebo_gui_switch.toggled.connect(self._gazebo_gui_changed)
        role_layout.addWidget(self.gazebo_gui_switch, 0, 2)
        role_layout.addWidget(QLabel('Gazebo FPS:'), 0, 3)
        self.gazebo_fps_selector = QComboBox()
        self.gazebo_fps_selector.addItems(['10', '15', '20', '30', '60'])
        saved_fps = str(
            self.settings.value('simulation/gazebo_gui_fps', 15, type=int)
        )
        if saved_fps not in {'10', '15', '20', '30', '60'}:
            saved_fps = '15'
        self.gazebo_fps_selector.setCurrentText(saved_fps)
        self.gazebo_fps_selector.setToolTip(
            'Maximum Gazebo window render rate. This does not change physics, '
            'sensor timestamps, or simulation clock speed.'
        )
        self.gazebo_fps_selector.currentTextChanged.connect(
            self._gazebo_fps_changed
        )
        role_layout.addWidget(self.gazebo_fps_selector, 0, 4)
        self.process_label = QLabel('Managed processes: none')
        role_layout.addWidget(self.process_label, 0, 5)
        role_layout.setColumnStretch(5, 1)
        root_layout.addLayout(role_layout)

        run_layout = QGridLayout()
        run_layout.addWidget(QLabel('Operator:'), 0, 0)
        self.operator_input = QLineEdit()
        self.operator_input.setPlaceholderText('name or initials')
        self.operator_input.textChanged.connect(self._update_controls)
        run_layout.addWidget(self.operator_input, 0, 1)
        run_layout.addWidget(QLabel('Scenario:'), 0, 2)
        self.scenario_input = QLineEdit()
        self.scenario_input.setPlaceholderText('route / conditions / test purpose')
        run_layout.addWidget(self.scenario_input, 0, 3)
        self.lightweight_recording = QCheckBox('Lightweight recording')
        self.lightweight_recording.setChecked(True)
        self.lightweight_recording.setToolTip(
            'Keep scans, odometry, TF, IMU, commands and logs. Exclude camera '
            'images unless RGB-D capture is selected. Uncheck to include visualization topics.'
        )
        run_layout.addWidget(self.lightweight_recording, 1, 0, 1, 4)
        self.d455_navigation = QCheckBox('Use D455 depth for navigation')
        self.d455_navigation.setChecked(
            self.settings.value('camera/navigation', True, type=bool))
        self.d455_navigation.setToolTip(
            'Adds a 5 Hz depth-only obstacle cloud to the local costmap. '
            'Select before starting the robot stack.')
        self.rgbd_capture = QCheckBox('Record RGB-D for offline mapping')
        self.rgbd_capture.setChecked(
            self.settings.value('camera/rgbd_capture', False, type=bool))
        self.rgbd_capture.setToolTip(
            'Enables native color and depth at 640x480/15 FPS and records '
            'images, calibration and metadata. Reconstruct clouds/alignment offline. '
            'Select before starting the robot stack.')
        self.d455_navigation.toggled.connect(
            lambda checked: self.settings.setValue('camera/navigation', checked))
        self.rgbd_capture.toggled.connect(
            lambda checked: self.settings.setValue('camera/rgbd_capture', checked))
        run_layout.addWidget(self.d455_navigation, 2, 0, 1, 2)
        run_layout.addWidget(self.rgbd_capture, 2, 2, 1, 2)


        run_layout.setColumnStretch(3, 1)
        root_layout.addLayout(run_layout)

        self.run_label = QLabel(f'Run storage: {self.runs_dir}')
        self.run_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        root_layout.addWidget(self.run_label)

        map_layout = QGridLayout()
        map_layout.addWidget(QLabel('Map name:'), 0, 0)
        self.map_name_input = QLineEdit()
        self.map_name_input.setPlaceholderText('example: warehouse_east')
        map_layout.addWidget(self.map_name_input, 0, 1)
        map_layout.addWidget(
            QLabel(f'Saved under: {self.workspace / "maps"}'), 0, 2
        )
        map_layout.setColumnStretch(2, 1)
        root_layout.addLayout(map_layout)

        remote_layout = QGridLayout()
        remote_layout.addWidget(QLabel('Transfer:'), 0, 0)
        self.transfer_direction = QComboBox()
        self.transfer_direction.addItems(['Upload run', 'Download run'])
        remote_layout.addWidget(self.transfer_direction, 0, 1)
        remote_layout.addWidget(QLabel('SSH host:'), 0, 2)
        self.remote_host_input = QLineEdit()
        self.remote_host_input.setPlaceholderText('user@computer')
        remote_layout.addWidget(self.remote_host_input, 0, 3)
        remote_layout.addWidget(QLabel('Remote runs:'), 1, 0)
        self.remote_path_input = QLineEdit('~/test_ws/runs')
        remote_layout.addWidget(self.remote_path_input, 1, 1)
        remote_layout.addWidget(QLabel('Remote run name:'), 1, 2)
        self.remote_run_input = QLineEdit()
        self.remote_run_input.setPlaceholderText('needed for download')
        remote_layout.addWidget(self.remote_run_input, 1, 3)
        remote_layout.addWidget(QLabel('Git commit message:'), 2, 0)
        self.commit_message_input = QLineEdit()
        self.commit_message_input.setPlaceholderText('describe GUI changes')
        remote_layout.addWidget(self.commit_message_input, 2, 1, 1, 3)
        remote_layout.setColumnStretch(3, 1)
        root_layout.addLayout(remote_layout)

        self.notice = QLabel(
            'Run Preflight Check before starting hardware. Emergency Stop is '
            'a software stop; keep the physical emergency stop within reach.'
        )
        self.notice.setWordWrap(True)
        self.notice.setStyleSheet(
            'background: #fff3cd; border: 1px solid #e0b000; padding: 8px;'
        )
        root_layout.addWidget(self.notice)

        for group_name, actions in ACTION_GROUPS.items():
            group = QGroupBox(group_name)
            grid = QGridLayout(group)
            for index, action in enumerate(actions):
                button = QPushButton(action)
                button.setToolTip(ACTION_TOOLTIPS[action])
                self.buttons[action] = button
                grid.addWidget(button, index // 3, index % 3)
                if action in HIDDEN_SUPERVISOR_EXPLORATION_ACTIONS:
                    button.setVisible(False)
            root_layout.addWidget(group)

        self.output = QPlainTextEdit()
        self.output.setReadOnly(True)
        self.output.setMaximumBlockCount(2000)
        self.output.setPlaceholderText('Preflight and managed-process output')
        root_layout.addWidget(self.output, 1)

        self.buttons['Preflight Check'].clicked.connect(self.run_preflight)
        self.buttons['Start Robot'].clicked.connect(self.start_robot)
        self.buttons['Stop Robot'].clicked.connect(self.stop_robot)
        self.buttons['Start Xbox Teleop'].clicked.connect(
            self.start_xbox_teleop
        )
        self.buttons['Stop Xbox Teleop'].clicked.connect(
            self.stop_xbox_teleop
        )
        self.buttons['Emergency Stop'].clicked.connect(self.emergency_stop)
        self.buttons['Kill ROS Processes'].clicked.connect(
            self.kill_ros_processes
        )
        self.buttons['Kill ROS Processes'].setStyleSheet(
            'background: #b00020; color: white; font-weight: bold;'
        )
        self.buttons['Exploration E-Stop'].setStyleSheet(
            'background: #b00020; color: white; font-weight: bold;'
        )
        self.buttons['Open RViz'].clicked.connect(self.open_rviz)
        self.buttons['Open Gazebo'].clicked.connect(self.open_gazebo)
        self.buttons['Start Recording'].clicked.connect(self.start_recording)
        self.buttons['Stop Recording'].clicked.connect(self.stop_recording)
        self.buttons['Linear Calibration Test'].clicked.connect(
            self.start_linear_calibration
        )
        self.buttons['Analyze Linear Test'].clicked.connect(
            self.analyze_linear_calibration
        )
        self.buttons['Angular Calibration Test'].clicked.connect(
            self.start_angular_calibration
        )
        self.buttons['Analyze Angular Test'].clicked.connect(
            self.analyze_angular_calibration
        )
        for event_name in ('Goal', 'Collision', 'Near Miss', 'Intervention'):
            self.buttons[f'Mark {event_name}'].clicked.connect(
                lambda _checked=False, name=event_name: self.mark_event(name)
            )
        self.buttons['Start Mapping'].clicked.connect(self.start_mapping)
        self.buttons['Stop Mapping'].clicked.connect(self.stop_mapping)
        self.buttons['Save Map'].clicked.connect(self.save_map)
        self.buttons['Start Autonomous Exploration'].clicked.connect(
            self.start_autonomous_exploration
        )
        self.buttons['Pause Exploration'].clicked.connect(
            lambda: self.set_exploration_paused(True)
        )
        self.buttons['Resume Exploration'].clicked.connect(
            lambda: self.set_exploration_paused(False)
        )
        self.buttons['Stop Autonomous Exploration'].clicked.connect(
            self.stop_autonomous_exploration
        )
        self.buttons['Exploration E-Stop'].clicked.connect(
            lambda: self.set_exploration_emergency_stop(True)
        )
        self.buttons['Clear Exploration E-Stop'].clicked.connect(
            lambda: self.set_exploration_emergency_stop(False)
        )
        self.buttons['Start Demo Bringup'].clicked.connect(
            self.start_demo_bringup
        )
        self.buttons['Start Demo Loop'].clicked.connect(
            self.start_demo_loop
        )
        self.buttons['Stop Demo Bringup'].clicked.connect(
            self.stop_demo_bringup
        )
        self.buttons['Start Simulation'].clicked.connect(self.start_simulation)
        self.buttons['Stop Simulation'].clicked.connect(self.stop_simulation)
        self.buttons['Replay Selected Run'].clicked.connect(self.toggle_replay)
        self.buttons['Validate Selected Run'].clicked.connect(self.validate_run)
        self.buttons['Transfer Run'].clicked.connect(self.transfer_run)
        self.buttons['Download Code'].clicked.connect(self.download_code)
        self.buttons['Upload Code'].clicked.connect(self.upload_code)
        self.buttons['View Logs'].clicked.connect(self.view_logs)
        self.buttons['Flag & Open Logs'].clicked.connect(self.flag_and_open_logs)
        self.buttons['Rebuild & Restart Manager'].clicked.connect(
            self.rebuild_and_restart_manager
        )
        self.buttons['Install Desktop Launcher'].clicked.connect(
            self.install_desktop_launcher
        )

        tabs.addTab(self._build_configuration_tab(), 'Configuration')
        tabs.addTab(self._build_behavior_tree_tab(), 'Behavior Tree')
        self.camera_level_widget = CameraLevelWidget(self.ros_node)
        self.level_start = QPushButton('Start camera only')
        self.level_start.clicked.connect(self._start_level_camera)
        self.camera_level_widget.layout().addWidget(self.level_start)
        tabs.addTab(self.camera_level_widget, 'Camera Level')
        self.level_timer = QTimer(self)
        self.level_timer.setSingleShot(True)
        self.level_timer.timeout.connect(self._start_level_camera)
        tabs.currentChanged.connect(self._level_tab_changed)
        self.setCentralWidget(tabs)
        status = QStatusBar()
        status.showMessage('Ready for preflight')
        self.setStatusBar(status)

    def _level_tab_changed(self, index):
        self.level_timer.stop()
        if self.centralWidget().widget(index) is not self.camera_level_widget:
            if self._is_running('level_camera'):
                self._request_stop('level_camera')
            return
        self.camera_level_widget.source_status.setText(f'Observing {IMU_TOPIC}')
        if self._is_real_robot_role():
            # Give ROS discovery time to find an existing publisher first.
            self.level_timer.start(1000)
        elif not self._machine_selected():
            self.camera_level_widget.source_status.setText(
                'Use Start camera only to level the D455 without starting the robot.')
        else:
            self.camera_level_widget.source_status.setText(
                'Simulation mode observes the IMU only. Select Real robot to start the D455.')

    def _start_level_camera(self):
        self.level_timer.stop()
        if self._is_running('level_camera') or self.lidar_closing or self.lidar_kill_pending:
            return
        status = self.camera_level_widget.source_status
        existing = camera_in_use(self.ros_node)
        if existing:
            status.setText(existing)
            return
        if self._machine_selected() and not self._is_real_robot_role():
            return
        conflicts = self.CAMERA_OPERATIONS | {'recording', 'replay', 'simulation'}
        if self.lidar_pending or any(self._is_running(name) for name in conflicts):
            status.setText('No D455 IMU publisher. Check camera settings for the active run.')
            return
        status.setText('Camera-only session • leaving this tab stops the D455')
        self._start_process('level_camera', 'ros2', list(CAMERA_ARGUMENTS))

    def _build_drive_controls(self):
        box = QGroupBox('Physical drive authority')
        layout = QGridLayout(box)
        self.drive_status_label = QLabel('NO LOCAL DRIVE STATUS — motor commands disabled')
        self.drive_status_label.setWordWrap(True)
        layout.addWidget(self.drive_status_label, 0, 0, 1, 4)
        self.drive_mode_selector = QComboBox()
        self.drive_mode_selector.addItems(['manual', 'navigation', 'wall', 'autonomy', 'calibration'])
        self.drive_mode_selector.currentTextChanged.connect(self._drive_mode_changed)
        self.drive_reset_button = QPushButton('Reset stop')
        self.drive_reset_button.clicked.connect(self._reset_drive_stop)
        self.drive_arm_button = QPushButton('Arm drive')
        self.drive_arm_button.clicked.connect(lambda: self._enable_drive(True))
        self.drive_disarm_button = QPushButton('Disarm drive')
        self.drive_disarm_button.clicked.connect(lambda: self._enable_drive(False))
        for column, control in enumerate((self.drive_mode_selector, self.drive_reset_button,
                                          self.drive_arm_button, self.drive_disarm_button)):
            layout.addWidget(control, 1, column)
            control.setEnabled(False)
        note = QLabel('Start the stack, select a mode, reset, then arm. After a power-switch stop, '
                      'stop/disarm software before restoring 12 V. Switch position is not sensed.')
        note.setWordWrap(True)
        layout.addWidget(note, 2, 0, 1, 4)
        return box

    def _drive_status_callback(self, msg):
        try:
            data = json.loads(msg.data)
            if (data.get('state') not in ('LATCHED', 'DISARMED', 'ARMED') or
                    data.get('mode') not in ('manual', 'navigation', 'wall', 'autonomy', 'calibration') or
                    not isinstance(data.get('reason'), str) or
                    type(data.get('reset_pending')) is not bool or
                    type(data.get('driver_fresh')) is not bool):
                return
        except (ValueError, AttributeError):
            return
        self.drive_state = data
        self.drive_state_received = time.monotonic()

    def _refresh_drive_status(self):
        fresh = time.monotonic() - self.drive_state_received <= .5
        if not fresh or self.drive_state is None:
            self.drive_status_label.setText('LOCAL DRIVE STATUS STALE — no fresh drive authority status')
            for widget in (self.drive_mode_selector, self.drive_reset_button,
                           self.drive_arm_button, self.drive_disarm_button):
                widget.setEnabled(False)
            return
        state = self.drive_state
        self.drive_status_label.setText(
            f"{state['state']} • {state['mode']} • {state['reason']}")
        armed = state['state'] == 'ARMED'
        allowed = self._is_real_robot_role()
        self.drive_mode_selector.blockSignals(True)
        self.drive_mode_selector.setCurrentText(state['mode'])
        self.drive_mode_selector.blockSignals(False)
        self.drive_mode_selector.setEnabled(allowed and not armed and not state['reset_pending'])
        self.drive_reset_button.setEnabled(allowed and not armed and not state['reset_pending'])
        self.drive_arm_button.setEnabled(allowed and self.preflight_passed and
                                         bool(self.operator_input.text().strip()) and
                                         state['state'] == 'DISARMED' and state['driver_fresh'])
        self.drive_disarm_button.setEnabled(allowed)

    def _drive_call(self, service_type, name, request):
        client = self.drive_clients.get(name)
        if client is None:
            client = self.ros_node.create_client(service_type, name)
            self.drive_clients[name] = client
        if not client.service_is_ready():
            self.output.appendPlainText('Drive service unavailable: ' + name)
            return
        future = client.call_async(request)

        def finished(result):
            try:
                response = result.result()
                if hasattr(response, 'result'):
                    response = response.result
                success = getattr(response, 'success', getattr(response, 'successful', False))
                text = getattr(response, 'message', getattr(response, 'reason', ''))
                self.output.appendPlainText(f"Drive {'request accepted' if success else 'request rejected'}: {text}")
            except Exception as error:
                self.output.appendPlainText('Drive service failed: ' + str(error))
        future.add_done_callback(finished)

    def _send_drive_stop(self, asserted):
        self.drive_stop_asserted = asserted
        self.drive_stop_sequence += 1
        self.drive_stop_sent_at = time.monotonic()
        self.drive_stop_publisher.publish(String(data=json.dumps({
            'source': self.drive_stop_source, 'sequence': self.drive_stop_sequence,
            'asserted': asserted})))

    def _reset_drive_stop(self):
        if self.drive_stop_asserted and (
                not self.drive_state or self.drive_stop_source not in self.drive_state.get('stop_sources', [])):
            self.output.appendPlainText('Wait for the drive authority to acknowledge this stop before reset.')
            return
        self.stop_timer.stop()
        self._send_drive_stop(False)
        self._drive_call(Trigger, '/drive_authority/reset', Trigger.Request())

    def _enable_drive(self, enabled):
        if enabled and (not self._is_real_robot_role() or not self.preflight_passed or
                        not self.operator_input.text().strip()):
            QMessageBox.warning(self, 'Preflight required',
                                'Select Real robot, pass preflight and enter the operator before arming.')
            return
        if enabled and not self._confirm_motion_test('drive arming', 'permit new commands from the selected mode'):
            return
        self._drive_call(SetBool, '/drive_authority/set_enabled', SetBool.Request(data=enabled))

    def _drive_mode_changed(self, mode):
        request = SetParametersAtomically.Request(
            parameters=[Parameter('mode', value=mode).to_parameter_msg()])
        self._drive_call(SetParametersAtomically, '/drive_command_authority/set_parameters_atomically', request)

    def _build_configuration_tab(self):
        page = QWidget()
        page_layout = QVBoxLayout(page)
        introduction = QLabel(
            'These values are applied the next time a mapper or wall follower '
            'starts. Hover over a slider for the same description.'
        )
        introduction.setWordWrap(True)
        page_layout.addWidget(introduction)
        groups = {}
        rows = {}
        for key, specification in TUNING_VARIABLES.items():
            name, group_name, minimum, maximum, default, decimals, description = (
                specification
            )
            if group_name not in groups:
                box = QGroupBox(group_name)
                layout = QGridLayout(box)
                layout.setColumnStretch(1, 1)
                groups[group_name] = layout
                rows[group_name] = 0
                page_layout.addWidget(box)
            layout = groups[group_name]
            row = rows[group_name]
            scale = 10 ** decimals
            slider = QSlider(Qt.Horizontal)
            slider.setRange(round(minimum * scale), round(maximum * scale))
            stored = self.settings.value(f'tuning/{key}', default, type=float)
            stored = min(maximum, max(minimum, stored))
            slider.setValue(round(stored * scale))
            slider.setToolTip(description)
            value_label = QLabel()
            value_label.setMinimumWidth(55)
            description_label = QLabel(description)
            description_label.setWordWrap(True)
            description_label.setStyleSheet('color: #555;')
            slider.valueChanged.connect(
                lambda value, setting=key, digits=decimals, factor=scale:
                self._configuration_changed(setting, value, factor, digits)
            )
            self.config_sliders[key] = slider
            self.config_value_labels[key] = value_label
            layout.addWidget(QLabel(name), row, 0)
            layout.addWidget(slider, row, 1)
            layout.addWidget(value_label, row, 2)
            layout.addWidget(description_label, row + 1, 0, 1, 3)
            rows[group_name] += 2
            self._configuration_changed(key, slider.value(), scale, decimals)
        for group_name, layout in groups.items():
            section_reset = QPushButton(f'Reset {group_name} defaults')
            section_reset.setToolTip(
                f'Restore only the {group_name} sliders to documented defaults.'
            )
            section_reset.clicked.connect(
                lambda _checked=False, section=group_name:
                self._reset_configuration(section)
            )
            layout.addWidget(section_reset, rows[group_name], 0, 1, 3)
        reset = QPushButton('Reset tuning defaults')
        reset.setToolTip('Restore every tuning slider to its documented default.')
        reset.clicked.connect(lambda: self._reset_configuration())
        page_layout.addWidget(reset)
        page_layout.addStretch(1)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(page)
        return scroll

    def _build_behavior_tree_tab(self):
        page = QWidget()
        layout = QVBoxLayout(page)
        explanation = QLabel(
            'Live navigation supervisor and behavior editor. Select a leaf to '
            'see why it runs and tune its persistent settings. Changes apply '
            'the next time the wall follower starts.'
        )
        explanation.setWordWrap(True)
        layout.addWidget(explanation)
        self.behavior_tree_view = QTreeWidget()
        self.behavior_tree_view.setColumnCount(3)
        self.behavior_tree_view.setHeaderLabels(
            ['Behavior', 'Status', 'Plain-language detail']
        )
        self.behavior_tree_view.setAlternatingRowColors(True)
        self.behavior_tree_behaviors = {}
        layout.addWidget(self.behavior_tree_view, 1)

        def add_behavior(behavior, parent=None):
            item = QTreeWidgetItem([
                behavior.name, behavior.status.value, behavior.feedback_message
            ])
            if parent is None:
                self.behavior_tree_view.addTopLevelItem(item)
            else:
                parent.addChild(item)
            self.behavior_tree_items[behavior.id] = item
            self.behavior_tree_behaviors[id(item)] = behavior
            for child in behavior.children:
                add_behavior(child, item)

        add_behavior(self.supervisor_tree.root)
        self.behavior_tree_view.expandAll()
        self.behavior_tree_view.resizeColumnToContents(0)
        self.behavior_tree_editor = QGroupBox('Selected behavior settings')
        self.behavior_tree_editor_layout = QGridLayout(self.behavior_tree_editor)
        editor_scroll = QScrollArea()
        editor_scroll.setWidgetResizable(True)
        editor_scroll.setMinimumHeight(300)
        editor_scroll.setWidget(self.behavior_tree_editor)
        layout.addWidget(editor_scroll)
        self.behavior_tree_view.currentItemChanged.connect(
            self._behavior_tree_selection_changed
        )
        if self.behavior_tree_view.topLevelItemCount():
            self.behavior_tree_view.setCurrentItem(
                self.behavior_tree_view.topLevelItem(0)
            )
        open_viewer = QPushButton('Open py_trees ROS Viewer')
        open_viewer.setToolTip(
            'Open the official external viewer and connect to this tree snapshot stream.'
        )
        open_viewer.clicked.connect(self.open_behavior_tree_viewer)
        layout.addWidget(open_viewer)
        return page

    def _behavior_tree_selection_changed(self, item, _previous=None):
        """Build a synchronized editor for the selected behaviour leaf."""
        layout = self.behavior_tree_editor_layout
        while layout.count():
            child = layout.takeAt(0)
            if child.widget() is not None:
                child.widget().hide()
                child.widget().deleteLater()
        behavior = self.behavior_tree_behaviors.get(id(item)) if item else None
        if behavior is None:
            return
        detail = QLabel(getattr(behavior, 'detail', '') or
                        'Supervisory branch; select one of its leaves to tune it.')
        detail.setWordWrap(True)
        layout.addWidget(detail, 0, 0, 1, 3)
        keys = tuple(getattr(behavior, 'setting_keys', ()))
        for row, key in enumerate(keys, 1):
            name, _group, minimum, maximum, _default, decimals, description = (
                TUNING_VARIABLES[key]
            )
            scale = 10 ** decimals
            editor = QSlider(Qt.Horizontal)
            editor.setRange(round(minimum * scale), round(maximum * scale))
            editor.setValue(self.config_sliders[key].value())
            editor.setToolTip(description)
            value = QLabel()
            value.setMinimumWidth(55)
            value.setText(f'{editor.value() / scale:.{decimals}f}')
            editor.valueChanged.connect(
                lambda raw, source=self.config_sliders[key], label=value,
                factor=scale, digits=decimals: (
                    source.setValue(raw),
                    label.setText(f'{raw / factor:.{digits}f}')
                )
            )
            self.config_sliders[key].valueChanged.connect(editor.setValue)
            control_row = row * 2 - 1
            description_label = QLabel(
                f'{description} Allowed range: {minimum:.{decimals}f}–'
                f'{maximum:.{decimals}f}; documented default: '
                f'{_default:.{decimals}f}. The saved value is used when the '
                'wall follower is next started.'
            )
            description_label.setWordWrap(True)
            description_label.setStyleSheet('color: #555; margin-bottom: 4px;')
            layout.addWidget(QLabel(name), control_row, 0)
            layout.addWidget(editor, control_row, 1)
            layout.addWidget(value, control_row, 2)
            layout.addWidget(
                description_label, control_row + 1, 0, 1, 3
            )
        if not keys:
            layout.addWidget(QLabel('This branch has no direct tuning values.'), 1, 0, 1, 3)
        else:
            reset = QPushButton('Reset this behavior to defaults')
            reset.clicked.connect(
                lambda _checked=False, selected=keys:
                self._reset_behavior_settings(selected)
            )
            layout.addWidget(reset, len(keys) * 2 + 1, 0, 1, 3)

    def _reset_behavior_settings(self, keys):
        for key in keys:
            default = TUNING_VARIABLES[key][4]
            decimals = TUNING_VARIABLES[key][5]
            self.config_sliders[key].setValue(round(default * 10 ** decimals))
        self.statusBar().showMessage('Restored defaults for selected behavior')

    def _supervisor_state(self):
        node_names = set(self.ros_node.get_node_names())
        navigation_active = any([
            self._is_running('simulation'),
            self._is_running('mapping'),
            self._is_running('autonomous_exploration'),
        ])
        return {
            'always': True,
            'emergency': self.stop_timer.isActive(),
            'system_ready': self.preflight_passed,
            'navigation_active': navigation_active,
            'localization': navigation_active and bool(
                {'/slam_toolbox', '/amcl', '/map_server'} & node_names
            ),
            'return_home': False,
            'dead_end_exit': False,
            'recovery': self.coordination_state == 'RECOVERY',
            'wall_following': (
                self.coordination_state == 'WALL_FOLLOWING'
            ),
            'wall_state': self.wall_behavior_state,
            'frontier_navigation': (
                self.coordination_state == 'FRONTIER_NAVIGATION'
            ),
        }

    def _wall_state_changed(self, message):
        self.wall_behavior_state = message.data

    def _coordination_state_changed(self, message):
        self.coordination_state = message.data

    def _exploration_status_changed(self, message):
        try:
            status = json.loads(message.data)
        except (json.JSONDecodeError, TypeError):
            return
        self.exploration_state = str(status.get('state', 'UNKNOWN'))
        self.exploration_paused = bool(status.get('paused', False))
        self.exploration_emergency_stopped = bool(
            status.get('emergency_stopped', False)
        )
        self.statusBar().showMessage(
            f'Autonomous exploration: {self.exploration_state}'
        )
        self._update_controls()

    def _spin_ros_once(self):
        rclpy.spin_once(self.ros_node, timeout_sec=0.0)
        self._tick_lidar()
        if time.monotonic() - self.drive_stop_sent_at >= .1:
            self._send_drive_stop(self.drive_stop_asserted)
        self._refresh_drive_status()

    def _tick_behavior_tree(self):
        self.supervisor_tree.tick()
        colors = {
            'SUCCESS': QColor('#c8e6c9'),
            'RUNNING': QColor('#fff3b0'),
            'FAILURE': QColor('#ffcdd2'),
            'INVALID': QColor('#eeeeee'),
        }
        for behavior in self.supervisor_tree.root.iterate():
            item = self.behavior_tree_items.get(behavior.id)
            if item is None:
                continue
            status = behavior.status.value
            item.setText(1, status)
            item.setText(2, behavior.feedback_message or '')
            for column in range(3):
                item.setBackground(column, colors[status])

    def open_behavior_tree_viewer(self):
        self._start_process(
            'behavior_tree_viewer', 'py-trees-tree-viewer', []
        )

    def _configuration_changed(self, key, slider_value, scale, decimals):
        value = slider_value / scale
        self.config_value_labels[key].setText(f'{value:.{decimals}f}')
        self.settings.setValue(f'tuning/{key}', value)

    def _reset_configuration(self, group_name=None):
        for key, specification in TUNING_VARIABLES.items():
            if group_name is not None and specification[1] != group_name:
                continue
            default = specification[4]
            decimals = specification[5]
            self.config_sliders[key].setValue(round(default * 10 ** decimals))
        label = group_name if group_name is not None else 'all tuning sections'
        self.statusBar().showMessage(f'Restored defaults: {label}')

    def _configuration_value(self, key):
        decimals = TUNING_VARIABLES[key][5]
        if decimals == 0:
            return self.config_sliders[key].value()
        return self.config_sliders[key].value() / 10 ** decimals

    def _save_configuration(self):
        """Flush every current slider value to persistent desktop settings."""
        for key in TUNING_VARIABLES:
            self.settings.setValue(
                f'tuning/{key}', self._configuration_value(key)
            )
        self.settings.setValue(
            'simulation/show_gazebo_gui', self.gazebo_gui_switch.isChecked()
        )
        self.settings.setValue(
            'simulation/gazebo_gui_fps', self.gazebo_fps_selector.currentText()
        )
        self.settings.sync()
        if self.settings.status() != QSettings.NoError:
            self.output.appendPlainText(
                'WARNING: configuration settings could not be saved.'
            )
            return False
        return True

    def _planner_launch_arguments(self):
        keys = (
            'robot_clearance', 'goal_clearance', 'waypoint_spacing',
            'minimum_frontier_size', 'minimum_goal_distance',
            'minimum_route_length', 'fallback_goal_distance',
            'fallback_route_length', 'route_horizon', 'planning_period',
            'preview_planning_period', 'preview_maximum_age',
            'maximum_route_poses', 'wall_heading_radius',
            'rolling_replan_poses', 'rolling_replan_distance',
            'information_weight', 'frontier_bonus', 'revisit_weight',
            'visited_radius', 'visit_record_spacing',
            'unavoidable_transit_threshold', 'travel_weight',
            'continuity_weight', 'forward_weight', 'reverse_penalty',
            'frontier_lateral_penalty', 'clearance_weight',
            'corridor_lookahead', 'corridor_half_width',
            'minimum_corridor_width',
            'route_extension_period',
            'wall_transit_weight', 'unavoidable_route_horizon',
            'progress_timeout', 'significant_progress',
            'discovery_progress_timeout', 'minimum_discovery_area_gain',
            'stuck_radius', 'stuck_timeout', 'recovery_backup_distance',
            'backup_replan_attempts',
        )
        arguments = [
            f'{key}:={self._configuration_value(key)}' for key in keys
        ]
        # The OpenCV map stores obstacle distance from the base origin. For a
        # parallel right wall, add the 0.45 m right footprint extent so this
        # preference uses the same nearest-body clearance as wall following.
        wall_transit_distance = (
            float(self._configuration_value("target_wall_distance")) + 0.45
        )
        arguments.append(f'wall_transit_distance:={wall_transit_distance}')
        return arguments

    def _slam_launch_arguments(self):
        keys = (
            'slam_map_update_interval', 'slam_resolution',
            'slam_minimum_travel_distance', 'slam_minimum_travel_heading',
            'slam_scan_buffer_size', 'slam_scan_buffer_distance',
            'slam_link_match_response', 'slam_link_scan_distance',
            'slam_loop_search_distance',
        )
        return [f'{key}:={self._configuration_value(key)}' for key in keys]

    def _autonomous_launch_arguments(self):
        mapping = {
            'wall_clearance': 'target_wall_distance',
            'wall_speed': 'linear_speed',
            'wall_lost_timeout': 'wall_timeout',
            'wall_heading_gain': 'heading_gain',
            'wall_distance_gain': 'distance_gain',
            'wall_turn_speed': 'turn_speed',
            'wall_front_stop_distance': 'front_stop_distance',
            'wall_emergency_clearance': 'emergency_front_distance',
        }
        return [
            f'{argument}:={self._configuration_value(setting)}'
            for argument, setting in mapping.items()
        ]

    def _role_changed(self):
        self._cancel_scan_preflight()
        self.preflight_passed = False
        self.statusBar().showMessage('Role changed — run preflight again')
        self._update_controls()

    def _machine_selected(self):
        return self.role_selector.currentIndex() in (1, 2)

    def _is_real_robot_role(self):
        return self.role_selector.currentIndex() == 1

    def _set_workflow_styles(
        self, real_robot, running, recording, mapping, simulation,
        replaying, exploring, demo_bringup,
    ):
        """Highlight the next action and make active stop actions conspicuous."""
        green = (
            'background: #2e7d32; color: white; font-weight: bold; '
            'border: 2px solid #1b5e20; padding: 5px;'
        )
        green_input = (
            'background: #e8f5e9; border: 2px solid #2e7d32; padding: 3px;'
        )
        red = (
            'background: #c62828; color: white; font-weight: bold; '
            'border: 2px solid #8e0000; padding: 5px;'
        )
        for button in self.buttons.values():
            button.setStyleSheet('')
        self.buttons['Kill ROS Processes'].setStyleSheet(
            'background: #b00020; color: white; font-weight: bold;'
        )
        self.buttons['Exploration E-Stop'].setStyleSheet(
            'background: #b00020; color: white; font-weight: bold;'
        )
        self.role_selector.setStyleSheet('')
        self.operator_input.setStyleSheet('')

        operator_ready = bool(self.operator_input.text().strip())
        if not self._machine_selected():
            self.role_selector.setStyleSheet(green_input)
        elif not self.preflight_passed:
            self.buttons['Preflight Check'].setStyleSheet(green)
        elif not operator_ready:
            self.operator_input.setStyleSheet(green_input)
        elif not any((running, mapping, simulation, replaying)):
            primary = 'Start Robot' if real_robot else 'Start Simulation'
            if self.buttons[primary].isEnabled():
                self.buttons[primary].setStyleSheet(green)
            if real_robot and self.buttons['Start Mapping'].isEnabled():
                self.buttons['Start Mapping'].setStyleSheet(green)
            if self.buttons['Start Autonomous Exploration'].isEnabled():
                self.buttons['Start Autonomous Exploration'].setStyleSheet(green)
        elif real_robot and not exploring:
            action = 'Start Autonomous Exploration'
            if self.buttons[action].isEnabled():
                self.buttons[action].setStyleSheet(green)
        elif real_robot and not demo_bringup:
            if self.buttons['Start Demo Bringup'].isEnabled():
                self.buttons['Start Demo Bringup'].setStyleSheet(green)
        elif demo_bringup:
            if self.buttons['Start Demo Loop'].isEnabled():
                self.buttons['Start Demo Loop'].setStyleSheet(green)

        stop_states = {
            'Stop Robot': running,
            'Stop Xbox Teleop': self._is_running('xbox_teleop'),
            'Stop Recording': recording,
            'Stop Mapping': mapping,
            'Stop Simulation': simulation or replaying,
            'Stop Autonomous Exploration': exploring,
            'Stop Demo Bringup': demo_bringup,
        }
        for action, active in stop_states.items():
            if active:
                self.buttons[action].setStyleSheet(red)
        if exploring and self.exploration_emergency_stopped:
            self.buttons['Clear Exploration E-Stop'].setStyleSheet(green)
        elif exploring and self.exploration_paused:
            self.buttons['Resume Exploration'].setStyleSheet(green)
        elif exploring:
            self.buttons['Pause Exploration'].setStyleSheet(red)

    def _gazebo_gui_changed(self, show_gui):
        """Persist and apply the Gazebo client preference."""
        self.settings.setValue('simulation/show_gazebo_gui', show_gui)
        self.settings.sync()
        if self._is_running('simulation'):
            if show_gui:
                self.open_gazebo()
            else:
                self._request_stop('gazebo_client')
                self.statusBar().showMessage(
                    'Gazebo GUI closed; simulation continues headless'
                )
        self._update_controls()

    def _gazebo_fps_changed(self, fps):
        """Persist the client-only Gazebo render limit."""
        self.settings.setValue('simulation/gazebo_gui_fps', int(fps))
        self.settings.sync()
        if self._is_running('gazebo_client'):
            self._request_stop('gazebo_client')
            QTimer.singleShot(750, self.open_gazebo)
            self.statusBar().showMessage(
                f'Restarting Gazebo GUI with a {fps} FPS limit'
            )

    def _update_controls(self):
        running = self._is_running('robot')
        recording = self._is_running('recording')
        mapping = self._is_running('mapping')
        saving_map = self._is_running('save_map')
        simulation = self._is_running('simulation')
        replaying = any(
            self._is_running(name)
            for name in ('replay', 'replay_rviz', 'replay_robot_description')
        )
        exploring = self._is_running('autonomous_exploration')
        demo_bringup = self._is_running('demo_bringup')
        demo_loop_start = self._is_running('demo_loop_start')
        xbox_teleop = self._is_running('xbox_teleop')
        gazebo_client = self._is_running('gazebo_client')
        validating = self._is_running('validation')
        transferring = self._is_running('transfer')
        linear_calibration = self._is_running('linear_calibration')
        angular_calibration = self._is_running('angular_calibration')
        physics_analysis = self._is_running('physics_analysis')
        calibration_running = linear_calibration or angular_calibration
        camera_busy = (running or mapping or exploring or demo_bringup or recording
                       or bool(self.lidar_pending))
        self.d455_navigation.setEnabled(not camera_busy)
        self.rgbd_capture.setEnabled(not camera_busy)
        self.lightweight_recording.setEnabled(not recording)
        machine_selected = self._machine_selected()
        real_robot = self._is_real_robot_role()
        leveling = self._is_running('level_camera')
        self.level_start.setEnabled((real_robot or not machine_selected) and not leveling)
        for action, button in self.buttons.items():
            button.setEnabled(action in IMPLEMENTED_ACTIONS)
            if action not in IMPLEMENTED_ACTIONS:
                button.setToolTip('Planned for a later step')
        self.buttons['Preflight Check'].setEnabled(machine_selected)
        self.buttons['Start Robot'].setEnabled(
            real_robot and self.preflight_passed and not running
            and not mapping and not exploring
        )
        self.buttons['Stop Robot'].setEnabled(running)
        self.buttons['Start Xbox Teleop'].setEnabled(
            real_robot
            and self.preflight_passed
            and running
            and not mapping
            and not xbox_teleop
        )
        self.buttons['Stop Xbox Teleop'].setEnabled(xbox_teleop)
        self.buttons['Emergency Stop'].setEnabled(True)
        self.buttons['Kill ROS Processes'].setEnabled(True)
        self.buttons['Open Gazebo'].setEnabled(
            simulation
            and self.gazebo_gui_switch.isChecked()
            and not gazebo_client
        )
        self.buttons['Start Recording'].setEnabled(
            self.preflight_passed and not recording
        )
        self.buttons['Stop Recording'].setEnabled(recording)
        self.buttons['Linear Calibration Test'].setEnabled(
            self.preflight_passed
            and not calibration_running
            and not replaying
            and not mapping
            and not exploring
        )
        self.buttons['Angular Calibration Test'].setEnabled(
            self.preflight_passed
            and not calibration_running
            and not replaying
            and not mapping
            and not exploring
        )
        self.buttons['Analyze Linear Test'].setEnabled(
            not recording and not physics_analysis
        )
        self.buttons['Analyze Angular Test'].setEnabled(
            not recording and not physics_analysis
        )
        for event_name in ('Goal', 'Collision', 'Near Miss', 'Intervention'):
            self.buttons[f'Mark {event_name}'].setEnabled(recording)
        self.buttons['Start Mapping'].setEnabled(
            real_robot and self.preflight_passed and not running
            and not mapping and not exploring
        )
        self.buttons['Stop Mapping'].setEnabled(mapping or 'mapping' in self.lidar_pending)
        self.buttons['Save Map'].setEnabled(
            (mapping or simulation or exploring) and not saving_map
        )
        self.buttons['Start Autonomous Exploration'].setEnabled(
            not exploring
        )
        if exploring:
            self.buttons['Start Autonomous Exploration'].setToolTip(
                'Autonomous exploration is already running.'
            )
        else:
            self.buttons['Start Autonomous Exploration'].setToolTip(
                ACTION_TOOLTIPS['Start Autonomous Exploration']
                + ' Click to see any unmet startup requirement.'
            )
        self.buttons['Pause Exploration'].setEnabled(
            exploring
            and not self.exploration_paused
            and not self.exploration_emergency_stopped
        )
        self.buttons['Resume Exploration'].setEnabled(
            exploring
            and self.exploration_paused
            and not self.exploration_emergency_stopped
        )
        self.buttons['Stop Autonomous Exploration'].setEnabled(exploring or 'autonomous_exploration' in self.lidar_pending)
        self.buttons['Exploration E-Stop'].setEnabled(
            exploring and not self.exploration_emergency_stopped
        )
        self.buttons['Clear Exploration E-Stop'].setEnabled(
            exploring and self.exploration_emergency_stopped
        )
        self.buttons['Start Demo Bringup'].setEnabled(
            self.preflight_passed
            and real_robot
            and not running
            and not mapping
            and not exploring
            and not demo_bringup
            and not replaying
        )
        self.buttons['Start Demo Loop'].setEnabled(
            demo_bringup and not demo_loop_start
        )
        self.buttons['Stop Demo Bringup'].setEnabled(demo_bringup or 'demo_bringup' in self.lidar_pending)
        self.buttons['Start Simulation'].setEnabled(
            not real_robot
            and self.preflight_passed
            and not simulation
            and not running
            and not mapping
            and not exploring
        )
        self.buttons['Stop Simulation'].setEnabled(simulation or replaying)
        self.buttons['Replay Selected Run'].setEnabled(
            not real_robot
            and self.preflight_passed
            and not recording
            and not running
            and not mapping
        )
        self.buttons['Replay Selected Run'].setText(
            'Stop Replay' if replaying else 'Replay Selected Run'
        )
        self.buttons['Validate Selected Run'].setEnabled(
            not recording and not validating
        )
        self.buttons['Transfer Run'].setEnabled(
            not recording and not transferring
        )
        self.buttons['Rebuild & Restart Manager'].setEnabled(
            not any(self._is_running(name) for name in self.processes)
        )
        self.buttons['Download Code'].setEnabled(not any([
            running, recording, mapping, simulation, replaying, exploring,
            demo_bringup,
        ]))
        self.buttons['Upload Code'].setEnabled(not any([
            running, recording, mapping, simulation, replaying, exploring,
            demo_bringup,
        ]))
        self.buttons['View Logs'].setEnabled(True)
        self.buttons['Flag & Open Logs'].setEnabled(True)
        self.buttons['Install Desktop Launcher'].setEnabled(True)
        active = []
        if leveling:
            active.append('level camera')
        if running:
            active.append('robot')
        if recording:
            active.append('recording')
        if mapping:
            active.append('mapping')
        if saving_map:
            active.append('map saver')
        if simulation:
            active.append('simulation')
        if replaying:
            active.append('replay')
        if exploring:
            active.append(f'autonomous exploration ({self.exploration_state})')
        if demo_bringup:
            active.append('demo bringup')
        if demo_loop_start:
            active.append('demo loop request')
        if xbox_teleop:
            active.append('Xbox teleop')
        if gazebo_client:
            active.append('Gazebo window')
        if validating:
            active.append('validation')
        if transferring:
            active.append('transfer')
        self.role_selector.setEnabled(not any([
            running, recording, mapping, simulation, replaying, exploring,
            demo_bringup, xbox_teleop,
        ]))
        self.process_label.setText(
            f'Managed processes: {", ".join(active)} running' if active
            else 'Managed processes: none'
        )
        self._set_workflow_styles(
            real_robot, running, recording, mapping, simulation, replaying,
            exploring, demo_bringup,
        )

    def _is_running(self, name):
        process = self.processes.get(name)
        return process is not None and process.state() != QProcess.NotRunning

    def _check_ros_package(self, package):
        try:
            result = subprocess.run(
                ['ros2', 'pkg', 'prefix', package],
                capture_output=True,
                check=False,
                text=True,
                timeout=5,
            )
            return result.returncode == 0
        except (OSError, subprocess.TimeoutExpired):
            return False

    def run_preflight(self):
        self._cancel_scan_preflight()
        if not self._machine_selected():
            self.statusBar().showMessage('Select this machine before preflight')
            return
        real_robot = self._is_real_robot_role()
        checks = [
            ('ROS 2 command', shutil.which('ros2') is not None, True),
            ('Workspace', self.workspace.is_dir(), True),
            (
                'robot_run_manager package',
                self._check_ros_package('robot_run_manager'),
                True,
            ),
            (
                'generic_motor_driver package',
                self._check_ros_package('generic_motor_driver'),
                real_robot,
            ),
            (
                'Autonomous exploration workspace',
                self.autonomy_workspace is not None
                and (
                    self.autonomy_workspace / 'install' / 'setup.bash'
                ).is_file(),
                False,
            ),
            ('Graphical display', bool(os.environ.get('DISPLAY')), False),
            ('Git command', shutil.which('git') is not None, False),
            ('SSH command', shutil.which('ssh') is not None, False),
            ('Rsync command', shutil.which('rsync') is not None, False),
        ]
        if real_robot:
            checks.extend([
                ('Motor device /dev/ttyUSB0', Path('/dev/ttyUSB0').exists(), True),
                ('Optional relay device /dev/ttyACM0 (disabled by default)', Path('/dev/ttyACM0').exists(), False),
                ('LiDAR device /dev/lidar', Path('/dev/lidar').exists(), False),
                ('Physical emergency stop confirmed', False, False),
            ])
        else:
            checks.extend([
                ('Gazebo package', self._check_ros_package('gazebo_ros'), True),
                ('Nav2 package', self._check_ros_package('nav2_bringup'), True),
                ('RViz package', self._check_ros_package('rviz2'), True),
                ('xacro command', shutil.which('xacro') is not None, False),
                (
                    'Merged create2_demo package',
                    self._check_ros_package('create2_demo'),
                    True,
                ),
            ])

        checks.extend(self._scan_checks())
        self.output.appendPlainText('\nPRE-FLIGHT CHECK')
        required_ok = True
        for label, passed, required in checks:
            if required and not passed:
                required_ok = False
            requirement = 'required' if required else 'advisory'
            mark = 'PASS' if passed else ('FAIL' if required else 'WARN')
            self.output.appendPlainText(f'[{mark}] {label} ({requirement})')

        usage = shutil.disk_usage(self.workspace if self.workspace.exists() else Path.home())
        free_gib = usage.free / (1024 ** 3)
        disk_ok = free_gib >= 5.0
        required_ok = required_ok and disk_ok
        self.output.appendPlainText(
            f'[{"PASS" if disk_ok else "FAIL"}] Free disk: {free_gib:.1f} GiB '
            '(5 GiB required)'
        )
        self.preflight_passed = required_ok
        filters = [endpoint for endpoint in self.ros_node.get_publishers_info_by_topic('/scan_clear')
                   if endpoint.node_name == 'scan_clearer']
        if required_ok and len(filters) == 1:
            self.preflight_passed = False
            endpoint = filters[0]
            name = endpoint.node_namespace.rstrip('/') + '/' + endpoint.node_name
            self.scan_preflight_client = self.ros_node.create_client(GetParameters, name + '/get_parameters')
            request = GetParameters.Request(names=FILTER_PARAMETER_NAMES)
            self.scan_preflight_future = self.scan_preflight_client.call_async(request)
            self.scan_preflight_deadline = time.monotonic() + 5.0
            self.output.appendPlainText('Checking live scan filter settings...')
            QTimer.singleShot(50, self._poll_scan_preflight)
            self._update_controls()
            return
        result = 'PASSED' if required_ok else 'FAILED'
        self.output.appendPlainText(f'Preflight {result}.')
        self.statusBar().showMessage(f'Preflight {result}')
        self._update_controls()

    def _scan_checks(self):
        active = any(self._is_running(name) for name in
                     ('simulation', 'autonomous_exploration', 'mapping', 'demo_bringup'))
        return scan_checks(self.ros_node, active)

    def _cancel_scan_preflight(self):
        if self.scan_preflight_future is not None:
            self.scan_preflight_future.cancel()
            self.scan_preflight_future = None
        if self.scan_preflight_client is not None:
            self.ros_node.destroy_client(self.scan_preflight_client)
            self.scan_preflight_client = None

    def _poll_scan_preflight(self):
        future = self.scan_preflight_future
        if future is None:
            return
        errors = []
        if future.done():
            try:
                settings = dict(zip(FILTER_PARAMETER_NAMES,
                                    map(parameter_value_to_python, future.result().values)))
                errors = filter_settings_errors(settings, not self._is_real_robot_role())
            except Exception as exc:
                errors = [f'Cannot read scan filter settings: {exc}']
        elif time.monotonic() >= self.scan_preflight_deadline:
            errors = ['Scan filter parameter service timed out']
        else:
            QTimer.singleShot(50, self._poll_scan_preflight)
            return
        errors.extend(label for label, passed, required in self._scan_checks()
                      if required and not passed)
        self._cancel_scan_preflight()
        self.preflight_passed = not errors
        if errors:
            for error in errors:
                self.output.appendPlainText('[FAIL] ' + error)
            self.output.appendPlainText('Use Kill ROS Processes, then restart one stack and rerun Preflight.')
        else:
            self.output.appendPlainText('[PASS] Live scan filter settings match this pipeline.')
        result = 'PASSED' if self.preflight_passed else 'FAILED'
        self.output.appendPlainText(f'Preflight {result}.')
        self.statusBar().showMessage(f'Preflight {result}')
        self._update_controls()

    LIDAR_OPERATIONS = {'mapping', 'autonomous_exploration', 'demo_bringup'}
    CAMERA_OPERATIONS = {'robot', 'mapping', 'demo_bringup', 'autonomous_exploration'}

    def _ensure_lidar_driver(self):
        if self._is_running('lidar'):
            return True
        if self.lidar.start_client.service_is_ready() or self.lidar.stop_client.service_is_ready():
            self.output.appendPlainText('External lidar services detected; stop that driver before GUI-managed operations.')
            return False
        self._start_process('lidar', 'ros2', [
            'run', 'rplidar_ros', 'rplidar_node', '--ros-args',
            '-p', 'serial_port:=/dev/lidar', '-p', 'serial_baudrate:=115200',
            '-p', 'frame_id:=laser_frame', '-p', 'angle_compensate:=true',
            '-p', 'auto_standby:=false',
        ])
        return True

    def _tick_lidar(self):
        if self.lidar_kill_pending:
            return
        if (self._is_real_robot_role() and Path('/dev/lidar').exists()
                and not self.lidar_auto_attempted and not self.lidar_closing):
            self.lidar_auto_attempted = True
            self._ensure_lidar_driver()
        demand = bool(self.lidar_pending) or any(
            self._is_running(name) for name in self.LIDAR_OPERATIONS
        ) or self.lidar_always.isChecked()
        if self.lidar_always.isChecked():
            self.lidar_kill_hold = False
        self.lidar.tick(
            demand and not self.lidar_closing and not self.lidar_kill_hold, self._is_running('lidar'),
            self.lidar_timeout.value(),
        )
        label = self.lidar.state
        if label == 'OFFLINE':
            label = 'UNMANAGED'
        self.lidar_label.setText(f'LiDAR: {label}')
        self.lidar_label.setToolTip(
            self.lidar.error or ('Motor state unknown; select Real Robot to manage connected lidar.'
                                 if self.lidar.state == 'OFFLINE' else
                                 'Motor state is inferred from driver service responses.'))
        if self.lidar.state == 'AWAKE' and not self.lidar_closing:
            pending, self.lidar_pending = self.lidar_pending, {}
            for name, args in pending.items():
                self._start_process(name, *args, lidar_ready=True)
        elif self.lidar.state in ('FAULT', 'OFFLINE') and self.lidar_pending:
            self.output.appendPlainText('LiDAR startup failed: ' + (self.lidar.error or 'driver stopped'))
            self.lidar_pending.clear()
            self._update_controls()
        if self.lidar.state == 'FAULT':
            for name in self.LIDAR_OPERATIONS:
                if self._is_running(name):
                    self._begin_zero_velocity_burst()
                    self._request_stop(name)

    def _start_process(self, name, program, arguments, environment=None, lidar_ready=False):
        if name in self.CAMERA_OPERATIONS and self._is_running('level_camera'):
            self.statusBar().showMessage('Wait for the level camera to stop, then retry.')
            return
        if name in {'simulation', 'autonomous_exploration', 'mapping', 'demo_bringup'}:
            failures = [label for label, passed, required in self._scan_checks()
                        if required and not passed]
            if failures:
                self.preflight_passed = False
                self.output.appendPlainText('Scan pipeline check failed: ' + '; '.join(failures))
                self.output.appendPlainText('Use Kill ROS Processes, then rerun Preflight before starting.')
                self._update_controls()
                return
        if self.lidar_kill_pending and name in self.LIDAR_OPERATIONS | {'lidar'}:
            return
        if (name in self.LIDAR_OPERATIONS and self._is_real_robot_role()
                and not lidar_ready):
            if self._is_running(name) or name in self.lidar_pending or self.lidar_closing:
                return
            if self.lidar_pending:
                self.output.appendPlainText('Wait for lidar startup or cancel the pending operation first.')
                return
            if not self._ensure_lidar_driver():
                return
            self.lidar_kill_hold = False
            self.lidar_pending[name] = (program, arguments, environment)
            self.lidar.wake()
            self.output.appendPlainText(f'{name}: waiting for lidar services and fresh scans')
            self._update_controls()
            return
        if name in self.LIDAR_OPERATIONS and self._is_real_robot_role():
            arguments = list(arguments)
            if program == 'bash':
                arguments[-1] += ' use_lidar:=false'
            else:
                arguments.append('use_lidar:=false')

        if name in self.CAMERA_OPERATIONS and self._is_real_robot_role():
            arguments = list(arguments)
            camera_arguments = self._camera_launch_arguments()
            if program == 'bash':
                arguments[-1] += ' ' + ' '.join(camera_arguments)
            else:
                arguments.extend(camera_arguments)
        if self._is_running(name):
            return
        process = QProcess(self)
        process.setProperty('recording_process_name', name)
        if environment:
            process_environment = QProcessEnvironment.systemEnvironment()
            for key, value in environment.items():
                process_environment.insert(key, str(value))
            process.setProcessEnvironment(process_environment)
        process.setWorkingDirectory(str(self.workspace))
        process.setProcessChannelMode(QProcess.MergedChannels)
        process.readyReadStandardOutput.connect(
            lambda p=process: self._read_process_output(p)
        )
        process.started.connect(
            lambda n=name: self._process_started(n)
        )
        process.finished.connect(
            lambda code, status, n=name: self._process_finished(n, code, status)
        )
        process.errorOccurred.connect(
            lambda error, n=name: self._process_error(n, error)
        )
        self.processes[name] = process
        self.output.appendPlainText(
            f'Launching managed process: {program} {" ".join(arguments)}'
        )
        process.started.connect(lambda p=process: setattr(p, '_manager_pgid', int(p.processId())))
        process.start('setsid', ['--', program, *arguments])
        self._update_controls()

    def _read_process_output(self, process):
        data = bytes(process.readAllStandardOutput()).decode(errors='replace')
        if data:
            self._save_run_console(process.property('recording_process_name') or 'unknown', data)
            self.output.appendPlainText(data.rstrip())

    def _camera_launch_arguments(self):
        navigation = self.d455_navigation.isChecked()
        capture = self.rgbd_capture.isChecked()
        return [f'use_d455:={str(navigation or capture).lower()}',
                f'use_d455_navigation:={str(navigation).lower()}',
                f'use_d455_rgbd:={str(capture).lower()}']

    def _save_run_console(self, name, text):
        if getattr(self, 'active_run', None) is None:
            return
        try:
            with (self.active_run / 'logs' / 'console.jsonl').open(
                    'a', encoding='utf-8') as stream:
                process = getattr(self, 'processes', {}).get(name)
                stream.write(json.dumps({'received_unix_ns': time.time_ns(),
                                         'process': name,
                                         'pid': int(process.processId()) if process else None,
                                         'text': text}) + '\n')
        except OSError as exc:
            if not self.run_metadata.get('console_logging_error'):
                self.run_metadata['console_logging_error'] = str(exc)
                self.output.appendPlainText(f'Cannot save console logging: {exc}')

    def _process_started(self, name):
        self._save_run_console(name, 'started')
        self.output.appendPlainText(f'{name}: started')
        self.statusBar().showMessage(f'{name} running')
        self._update_controls()

    def _process_finished(self, name, exit_code, _exit_status):
        if name == 'level_camera':
            self.camera_level_widget.source_status.setText(
                'Camera stopped. Check the D455 connection and Operations log, then retry.')
        if name == 'kill_ros':
            self.lidar_kill_pending = False
        if name == 'lidar':
            self.lidar_pending.clear()
            self._begin_zero_velocity_burst()
            for operation in self.LIDAR_OPERATIONS:
                self._request_stop(operation)
        process = self.processes.get(name)
        if process is not None:
            self._read_process_output(process)
        self._save_run_console(name, f'exited with code {exit_code}')
        self.output.appendPlainText(f'{name}: exited with code {exit_code}')
        if name == 'recording':
            self._finalize_recording(exit_code)
        if name == 'autonomous_exploration':
            self.exploration_state = 'STOPPED'
            self.exploration_paused = False
            self.exploration_emergency_stopped = False
        if self.combined_wall_mapping and name in {
            'wall_follower', 'wandering_mapper',
        }:
            partner = (
                'wandering_mapper' if name == 'wall_follower'
                else 'wall_follower'
            )
            self.combined_wall_mapping = False
            self._request_stop(partner)
        self.statusBar().showMessage(f'{name} stopped')
        self._update_controls()

    def _process_error(self, name, error):
        if name == 'level_camera' and error == QProcess.FailedToStart:
            self.camera_level_widget.source_status.setText(
                'Could not start the camera. Check the Operations log.')
        if name == 'kill_ros':
            self.lidar_kill_pending = False
        self._save_run_console(name, f'process error {error}')
        if name == 'recording' and error == QProcess.FailedToStart:
            self._finalize_recording(-1)
        if name.startswith('recording_observer_') and self.run_metadata is not None:
            self.run_metadata['logging']['observer_error'] = str(error)
            self._write_metadata()
        self.output.appendPlainText(f'{name}: process error {error}')
        self._update_controls()

    def start_robot(self):
        if not self.preflight_passed or not self._is_real_robot_role():
            return
        answer = QMessageBox.warning(
            self,
            'Start real robot?',
            'Confirm the robot is raised or in a clear supervised area, the '
            'physical emergency stop works, and nobody is in its path.',
            QMessageBox.Ok | QMessageBox.Cancel,
            QMessageBox.Cancel,
        )
        if answer != QMessageBox.Ok:
            return
        self._start_process(
            'robot',
            'ros2',
            [
                'launch',
                'generic_motor_driver',
                'rectangular_robot.launch.py',
                'rviz:=false',
            ],
        )

    def _request_stop(self, name):
        self.lidar_pending.pop(name, None)
        self._update_controls()
        process = self.processes.get(name)
        if process is None or process.state() == QProcess.NotRunning:
            return
        self._signal_process_group(process, signal.SIGINT)
        QTimer.singleShot(3000, lambda p=process: self._kill_if_running(p))

    @staticmethod
    def _signal_process_group(process, sig):
        group = getattr(process, '_manager_pgid', 0)
        if group:
            try:
                os.killpg(group, sig)
                return
            except ProcessLookupError:
                pass
        if process.state() != QProcess.NotRunning:
            if sig == signal.SIGKILL:
                process.kill()
            else:
                process.terminate()

    @staticmethod
    def _kill_if_running(process):
        # The launch parent may have exited while one of its children survived.
        RunManagerWindow._signal_process_group(process, signal.SIGKILL)

    def stop_robot(self):
        self._begin_zero_velocity_burst()
        self._request_stop('xbox_teleop')
        self._request_stop('robot')
        self.statusBar().showMessage('Stopping robot stack')

    def start_xbox_teleop(self):
        if (
            not self.preflight_passed
            or not self._is_real_robot_role()
            or not self._is_running('robot')
            or self._is_running('mapping')
            or self._is_running('xbox_teleop')
        ):
            return
        if not Path('/dev/input/js0').exists():
            QMessageBox.critical(
                self,
                'Joystick unavailable',
                'Xbox teleoperation requires /dev/input/js0.',
            )
            return
        if self.ros_node.get_publishers_info_by_topic('/cmd_vel_joy'):
            self.output.appendPlainText('Joystick command publisher already exists in the robot stack.')
            return
        self._start_process(
            'xbox_teleop', 'ros2',
            ['run', 'teleop_twist_joy', 'teleop_node', '--ros-args',
             '--params-file', str(self.workspace / 'src/create_robot/create_driver/config/xbox_twist_mux.config.yaml'),
             '-r', '/cmd_vel:=/cmd_vel_joy'],
        )

    def stop_xbox_teleop(self):
        self._begin_zero_velocity_burst()
        self._request_stop('xbox_teleop')
        self.statusBar().showMessage('Stopping Xbox teleoperation')

    def start_mapping(self):
        if (
            not self.preflight_passed
            or not self._is_real_robot_role()
            or self._is_running('robot')
            or self._is_running('mapping')
        ):
            return
        if not Path('/dev/lidar').exists():
            QMessageBox.critical(
                self,
                'LiDAR unavailable',
                'Mapping requires the configured LiDAR device at /dev/lidar.',
            )
            return
        answer = QMessageBox.warning(
            self,
            'Start real-robot mapping?',
            'This starts the motor, D455, LiDAR, SLAM, Nav2, joystick, and RViz '
            'stack. Confirm a clear supervised area and working physical stop.',
            QMessageBox.Ok | QMessageBox.Cancel,
            QMessageBox.Cancel,
        )
        if answer != QMessageBox.Ok:
            return
        self._start_process(
            'mapping',
            'ros2',
            [
                'launch',
                'generic_motor_driver',
                'complete_robot_mapping.launch.py',
                'use_nav2:=true',
                'rviz:=true',
            ],
        )

    def stop_mapping(self):
        self.stop_wandering_mapper()
        self._begin_zero_velocity_burst()
        self._request_stop('mapping')
        self.statusBar().showMessage('Stopping mapping stack')

    def start_autonomous_exploration(self):
        if self._is_running('autonomous_exploration'):
            return
        if not self._machine_selected():
            QMessageBox.information(
                self,
                'Select a machine role',
                'Select Real Robot or Local Simulation, then run Preflight Check.',
            )
            return
        if not self.preflight_passed:
            QMessageBox.information(
                self,
                'Preflight required',
                'Run Preflight Check and resolve every required failure before '
                'starting autonomous motion.',
            )
            return
        if self.autonomy_workspace is None:
            QMessageBox.critical(
                self,
                'Autonomy workspace unavailable',
                'The manager could not find autonomous_exploration.launch.py. '
                'Set BIGSWEEP_WORKSPACE or place the workspace at '
                '~/BigSweepLogic.',
            )
            return
        real_robot = self._is_real_robot_role()
        simulation_running = self._is_running('simulation')
        conflicting = [
            name for name in (
                'robot', 'mapping', 'simulation', 'wall_follower', 'replay'
            )
            if self._is_running(name)
            and not (name == 'simulation' and not real_robot)
        ]
        if conflicting:
            QMessageBox.warning(
                self,
                'Stop conflicting processes',
                'Stop these managed processes before starting autonomous '
                f'exploration: {", ".join(conflicting)}.',
            )
            return
        setup_file = self.autonomy_workspace / 'install' / 'setup.bash'
        if not setup_file.is_file():
            QMessageBox.critical(
                self,
                'Autonomy workspace is not built',
                f'Build {self.autonomy_workspace} before starting exploration.',
            )
            return
        if real_robot and not Path('/dev/lidar').exists():
            QMessageBox.critical(
                self,
                'LiDAR unavailable',
                'Autonomous exploration requires /dev/lidar.',
            )
            return
        target = 'physical robot' if real_robot else 'Gazebo simulation'
        simulation_description = (
            'The exploration behaviors will attach to the running Gazebo and '
            'Nav2 stack.' if simulation_running else
            'Gazebo and RViz will start as part of the managed process.'
        )
        answer = QMessageBox.warning(
            self,
            'Start autonomous exploration?',
            f'This starts autonomous exploration on the {target}, including '
            'SLAM, right-wall following, frontier selection, and Nav2. '
            + (
                'The robot will move after readiness checks pass. Confirm a '
                'closed clear area and keep the physical emergency stop within reach.'
                if real_robot else simulation_description
            ),
            QMessageBox.Ok | QMessageBox.Cancel,
            QMessageBox.Cancel,
        )
        if answer != QMessageBox.Ok:
            return
        launch_file = (
            'autonomous_exploration.launch.py'
            if real_robot else
            'autonomous_exploration_sim.launch.py'
        )
        autonomy_arguments = ' '.join(self._autonomous_launch_arguments())
        command = (
            f'source {shlex.quote(str(setup_file))} && '
            'exec ros2 launch generic_motor_driver '
            f'{launch_file} {autonomy_arguments}'
        )
        if not real_robot and simulation_running:
            command += (
                ' attach_to_simulation:=True use_rviz:=False '
                'wall_command_topic:=/cmd_vel_nav'
            )
        self.exploration_state = 'STARTING'
        self.exploration_paused = False
        self.exploration_emergency_stopped = False
        self._start_process(
            'autonomous_exploration', 'bash', ['-lc', command]
        )

    def _call_exploration_service(self, operation, service, value):
        if not self._is_running('autonomous_exploration'):
            return
        self._start_process(
            f'exploration_{operation}',
            'ros2',
            [
                'service', 'call', service, 'std_srvs/srv/SetBool',
                f'{{data: {str(value).lower()}}}',
            ],
        )

    def set_exploration_paused(self, paused):
        self._call_exploration_service(
            'pause' if paused else 'resume',
            '/exploration_supervisor/set_paused',
            paused,
        )
        self.statusBar().showMessage(
            'Requesting exploration pause' if paused
            else 'Requesting exploration resume'
        )

    def set_exploration_emergency_stop(self, stopped):
        self._begin_zero_velocity_burst()
        self._call_exploration_service(
            'estop' if stopped else 'clear_estop',
            '/exploration_supervisor/set_emergency_stop',
            stopped,
        )
        self.statusBar().showMessage(
            'AUTONOMOUS EMERGENCY STOP REQUESTED' if stopped
            else 'Requesting autonomous emergency-stop reset'
        )

    def stop_autonomous_exploration(self):
        self.lidar_pending.pop('autonomous_exploration', None)
        if not self._is_running('autonomous_exploration'):
            return
        self._begin_zero_velocity_burst()
        self._call_exploration_service(
            'stop', '/exploration_supervisor/set_enabled', False
        )
        QTimer.singleShot(
            750, lambda: self._request_stop('autonomous_exploration')
        )
        self.statusBar().showMessage('Stopping autonomous exploration stack')

    def _safe_map_name(self):
        name = self.map_name_input.text().strip()
        if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,63}', name):
            return None
        return name

    def save_map(self):
        if (
            not (
                self._is_running('mapping')
                or self._is_running('simulation')
                or self._is_running('autonomous_exploration')
            )
            or self._is_running('save_map')
        ):
            return
        map_name = self._safe_map_name()
        if map_name is None:
            QMessageBox.warning(
                self,
                'Invalid map name',
                'Use 1–64 letters, numbers, underscores, or hyphens; start '
                'with a letter or number.',
            )
            return
        maps_dir = self.workspace / 'maps'
        maps_dir.mkdir(parents=True, exist_ok=True)
        map_prefix = maps_dir / map_name
        existing = [
            map_prefix.with_suffix('.yaml'),
            map_prefix.with_suffix('.pgm'),
        ]
        if any(path.exists() for path in existing):
            answer = QMessageBox.warning(
                self,
                'Replace existing map?',
                f'A map named {map_name} already exists. Replace its files?',
                QMessageBox.Yes | QMessageBox.Cancel,
                QMessageBox.Cancel,
            )
            if answer != QMessageBox.Yes:
                return
        self._start_process(
            'save_map',
            'ros2',
            ['run', 'nav2_map_server', 'map_saver_cli', '-f', str(map_prefix)],
        )
        self.output.appendPlainText(f'Saving map: {map_prefix}')

    def start_wandering_mapper(self):
        if (
            not self.preflight_passed
            or self._is_running('wandering_mapper')
            or not (
                self._is_running('mapping')
                or self._is_running('simulation')
            )
        ):
            return
        real_robot = self._is_real_robot_role()
        warning = (
            'The real robot will autonomously navigate toward unexplored map '
            'frontiers. Keep it supervised in a closed, clear area with the '
            'physical emergency stop in hand.'
            if real_robot else
            'The simulated robot will autonomously navigate toward unexplored '
            'map frontiers using Nav2.'
        )
        answer = QMessageBox.warning(
            self,
            'Start wandering mapper?',
            warning,
            QMessageBox.Ok | QMessageBox.Cancel,
            QMessageBox.Cancel,
        )
        if answer != QMessageBox.Ok:
            return
        self._start_process(
            'wandering_mapper', 'ros2', [
                'launch', 'create2_demo', 'wandering_mapping.launch.py',
                *self._planner_launch_arguments(),
            ],
        )

    def stop_wandering_mapper(self):
        if not self._is_running('wandering_mapper'):
            return
        self._request_stop('wandering_mapper')
        if self.combined_wall_mapping:
            self.combined_wall_mapping = False
            self._request_stop('wall_follower')
        self._begin_zero_velocity_burst()
        self.statusBar().showMessage('Stopping wandering mapper')

    def start_demo_bringup(self):
        if (
            not self.preflight_passed
            or not self._is_real_robot_role()
            or self._is_running('robot')
            or self._is_running('mapping')
            or self._is_running('autonomous_exploration')
            or self._is_running('demo_bringup')
            or self._is_running('replay')
        ):
            return
        if self.autonomy_workspace is None:
            QMessageBox.critical(
                self,
                'Demo workspace unavailable',
                'The manager could not find the BigSweep workspace. Set '
                'BIGSWEEP_WORKSPACE or place it at ~/BigSweepLogic.',
            )
            return
        setup_file = self.autonomy_workspace / 'install' / 'setup.bash'
        if not setup_file.is_file():
            QMessageBox.critical(
                self,
                'Demo workspace is not built',
                f'Build {self.autonomy_workspace} before starting the demo.',
            )
            return
        if not Path('/dev/lidar').exists():
            QMessageBox.critical(
                self,
                'LiDAR unavailable',
                'The demo navigation stack requires /dev/lidar.',
            )
            return
        answer = QMessageBox.warning(
            self,
            'Start demo navigation bringup?',
            'This starts the real robot driver, D455, LiDAR, map server, Nav2, '
            'RViz, Xbox controller input, and twist mux. The robot should not '
            'start the loop until you initialize its pose and press Start Demo '
            'Loop. Keep the physical emergency stop within reach.',
            QMessageBox.Ok | QMessageBox.Cancel,
            QMessageBox.Cancel,
        )
        if answer != QMessageBox.Ok:
            return
        command = (
            f'source {shlex.quote(str(setup_file))} && '
            'exec ros2 launch generic_motor_driver cleaning_bringup.launch.py '
            'start_cleaning:=false publish_initial_pose:=false rviz:=true'
        )
        self._start_process('demo_bringup', 'bash', ['-lc', command])

    def start_demo_loop(self):
        if (
            not self._is_running('demo_bringup')
            or self._is_running('demo_loop_start')
        ):
            return
        answer = QMessageBox.warning(
            self,
            'Start FullSB demo loop?',
            'Confirm the robot pose has been initialized in RViz and Nav2 is '
            'localized. This sends the FullSB center-loop CSV route to Nav2.',
            QMessageBox.Ok | QMessageBox.Cancel,
            QMessageBox.Cancel,
        )
        if answer != QMessageBox.Ok:
            return
        setup_file = self.autonomy_workspace / 'install' / 'setup.bash'
        action_ready = navigate_to_pose_server_ready_command()
        command = (
            f'source {shlex.quote(str(setup_file))} && '
            'for attempt in $(seq 1 60); do '
            f'{action_ready} && break; '
            'echo "Waiting for /navigate_to_pose action server..."; '
            'sleep 1; '
            'done; '
            f'if ! {action_ready}; then '
            'echo "ERROR: /navigate_to_pose action server is not available."; '
            'exit 1; '
            'fi; '
            'exec ros2 service call /start_coverage_cleaning '
            'std_srvs/srv/Trigger {}'
        )
        self._start_process('demo_loop_start', 'bash', ['-lc', command])

    def stop_demo_bringup(self):
        self.lidar_pending.pop('demo_bringup', None)
        if not self._is_running('demo_bringup'):
            return
        self._begin_zero_velocity_burst()
        self._request_stop('demo_loop_start')
        self._request_stop('demo_bringup')
        self.statusBar().showMessage('Stopping demo navigation bringup')

    def start_wall_follower(self):
        if (
            not self.preflight_passed
            or self._is_real_robot_role()
            or self._is_running('robot')
            or self._is_running('mapping')
            or self._is_running('wall_follower')
        ):
            return
        answer = QMessageBox.warning(
            self,
            'Start coordinated wall mapping?',
            'This will bring up the corridor Gazebo world, RViz, SLAM, Nav2, '
            'chassis-filtered LiDAR, the OpenCV global frontier planner, and '
            'clockwise wall tracing. Each behavior yields control to the other.',
            QMessageBox.Ok | QMessageBox.Cancel,
            QMessageBox.Cancel,
        )
        if answer != QMessageBox.Ok:
            return
        if not self._is_running('simulation'):
            self.start_simulation()
            QTimer.singleShot(1500, self._start_wall_follower_process)
        else:
            self._start_wall_follower_process()

    def _start_wall_follower_process(self):
        if (
            not self._is_running('simulation')
            or self._is_running('wall_follower')
        ):
            return
        if not self._is_running('wandering_mapper'):
            self._start_process(
                'wandering_mapper', 'ros2', [
                    'launch', 'create2_demo', 'wandering_mapping.launch.py',
                    *self._planner_launch_arguments(),
                ],
            )
        self.combined_wall_mapping = True
        wall_keys = (
            'target_wall_distance', 'inside_corner_front_clearance',
            'linear_speed', 'heading_gain',
            'distance_gain', 'turn_speed', 'front_stop_distance',
            'wall_timeout', 'nav2_wall_follow_distance',
            'wall_fit_inlier_distance', 'wall_fit_max_range',
            'wall_fit_minimum_span', 'minimum_handoff_wall_length',
            'handoff_heading_tolerance', 'handoff_distance_tolerance',
            'alignment_settle_time', 'alignment_escape_clearance',
            'outside_corner_loss_margin',
            'outside_corner_confirmation_time', 'outside_corner_turn_angle',
            'outside_corner_linear_speed', 'outside_corner_turn_speed',
            'outside_corner_timeout', 'dead_end_priority_multiplier',
            'revisited_right_turn_radius',
            'revisited_right_turn_minimum_age',
            'revisited_right_turn_clearance', 'right_turn_commitment_time',
            'emergency_front_distance',
            'minimum_corridor_width', 'corridor_lookahead',
            'narrow_corridor_confirmation_time',
            'dead_end_minimum_depth', 'dead_end_side_max_distance',
            'exploration_evaluation_period', 'minimum_free_area_gain',
            'loop_return_radius', 'loop_minimum_age',
            'retrace_radius', 'retrace_minimum_age',
            'retrace_minimum_length', 'retrace_overlap_ratio',
            'global_planning_cooldown',
        )
        wall_parameters = []
        for key in wall_keys:
            wall_parameters.extend([
                '-p', f'{key}:={self._configuration_value(key)}'
            ])
        self._start_process(
            'wall_follower',
            'ros2',
            [
                'run',
                'create2_demo',
                'clockwise_wall_tracer.py',
                '--ros-args',
                '-p', 'use_sim_time:=true',
                *wall_parameters,
            ],
        )

    def stop_wall_follower(self):
        if not self._is_running('wall_follower'):
            return
        self._request_stop('wall_follower')
        if self.combined_wall_mapping:
            self.combined_wall_mapping = False
            self._request_stop('wandering_mapper')
        self._begin_zero_velocity_burst()
        self.statusBar().showMessage('Stopping wall follower')

    def start_simulation(self):
        if (
            self._is_real_robot_role()
            or not self.preflight_passed
            or self._is_running('simulation')
            or self._is_running('robot')
            or self._is_running('mapping')
        ):
            return
        self._start_process(
            'simulation',
            'ros2',
            [
                'launch',
                'create2_demo',
                'rectangular_robot_demo.launch.py',
                'headless:=True',
                'use_rviz:=True',
                'start_wall_follower:=false',
                'use_slam:=False',
                'nav2_body_clearance:='
                f'{self._configuration_value("robot_clearance")}',
                *self._slam_launch_arguments(),
            ],
        )
        if self.gazebo_gui_switch.isChecked():
            QTimer.singleShot(3000, self.open_gazebo)

    def stop_simulation(self):
        if self._is_running('autonomous_exploration'):
            self.stop_autonomous_exploration()
        self.stop_wandering_mapper()
        self.stop_wall_follower()
        self._request_stop('replay_robot_description')
        self._request_stop('replay_rviz')
        self._request_stop('replay')
        self._request_stop('gazebo_client')
        self._request_stop('simulation')
        self.statusBar().showMessage('Stopping simulation and replay')

    @staticmethod
    def _resolve_bag_directory(selected_path):
        selected = Path(selected_path)
        if (selected / 'metadata.yaml').is_file():
            return selected
        nested_bag = selected / 'bag'
        if (nested_bag / 'metadata.yaml').is_file():
            return nested_bag
        return None

    def toggle_replay(self):
        if any(
            self._is_running(name)
            for name in ('replay', 'replay_rviz', 'replay_robot_description')
        ):
            self._request_stop('replay_robot_description')
            self._request_stop('replay_rviz')
            self._request_stop('replay')
            return
        if (
            self._is_real_robot_role()
            or not self.preflight_passed
            or self._is_running('recording')
            or self._is_running('robot')
            or self._is_running('mapping')
        ):
            return
        if not os.environ.get('DISPLAY'):
            QMessageBox.warning(
                self,
                'No graphical display',
                'Replay visualization requires a graphical display so RViz can '
                'open. Start the manager from the desktop session or set DISPLAY.',
            )
            return
        selected = QFileDialog.getExistingDirectory(
            self,
            'Select a run folder or rosbag folder',
            str(self.runs_dir),
        )
        if not selected:
            return
        bag_directory = self._resolve_bag_directory(selected)
        if bag_directory is None:
            QMessageBox.warning(
                self,
                'No rosbag found',
                'Select a run containing bag/metadata.yaml or select the bag '
                'directory itself.',
            )
            return
        answer = QMessageBox.warning(
            self,
            'Replay recorded topics?',
            'Replay can publish recorded velocity, sensor, odometry, and TF '
            'topics. Continue only on an isolated development ROS domain.',
            QMessageBox.Ok | QMessageBox.Cancel,
            QMessageBox.Cancel,
        )
        if answer != QMessageBox.Ok:
            return
        run_directory = (
            bag_directory.parent
            if bag_directory.name == 'bag'
            else bag_directory
        )
        xacro_path = replay_robot_description_xacro(self.workspace, run_directory)
        if xacro_path is not None:
            self._start_process(
                'replay_robot_description',
                'bash',
                ['-lc', replay_robot_description_command(xacro_path)],
            )
        else:
            self.output.appendPlainText(
                'Replay warning: no robot URDF xacro found; RViz robot model may '
                'not display.'
            )
        rviz_config = replay_rviz_config(self.workspace)
        rviz_arguments = []
        if rviz_config.is_file():
            rviz_arguments = ['-d', str(rviz_config)]
        else:
            self.output.appendPlainText(
                f'Replay warning: RViz config not found: {rviz_config}'
            )
        rviz_arguments.extend(['--ros-args', '-p', 'use_sim_time:=true'])
        self._start_process('replay_rviz', 'rviz2', rviz_arguments)
        qos_overrides = (
            Path.home() / '.ros' / 'robot_run_manager'
            / 'replay_qos_overrides.yaml'
        )
        qos_overrides.parent.mkdir(parents=True, exist_ok=True)
        qos_overrides.write_text(replay_qos_overrides_text(), encoding='utf-8')
        self._start_process(
            'replay',
            'ros2',
            replay_bag_arguments(bag_directory, qos_overrides),
        )
        self.output.appendPlainText(f'Replaying bag: {bag_directory}')

    def _select_run(self, title):
        selected = QFileDialog.getExistingDirectory(
            self,
            title,
            str(self.runs_dir),
        )
        if not selected:
            return None
        run = Path(selected).resolve()
        if not (run / 'metadata.json').is_file():
            QMessageBox.warning(
                self,
                'Invalid run folder',
                'Select a run folder containing metadata.json.',
            )
            return None
        return run

    def validate_run(self):
        run = self._select_run('Select a run to validate')
        if run is None:
            return
        self._start_process(
            'validation',
            'ros2',
            ['run', 'robot_run_manager', 'validate_run', str(run)],
        )
        self.output.appendPlainText(f'Validating and hashing: {run}')

    @staticmethod
    def _valid_remote_settings(host, remote_path):
        host_ok = bool(re.fullmatch(r'[A-Za-z0-9_.@-]+', host))
        path_ok = bool(re.fullmatch(r'[A-Za-z0-9_./~-]+', remote_path))
        return host_ok and path_ok

    def transfer_run(self):
        host = self.remote_host_input.text().strip()
        remote_path = self.remote_path_input.text().strip().rstrip('/')
        if not self._valid_remote_settings(host, remote_path):
            QMessageBox.warning(
                self,
                'Invalid transfer settings',
                'Enter an SSH host such as user@computer and a remote path '
                'without spaces or shell characters.',
            )
            return
        ssh_command = 'ssh -o BatchMode=yes -o ConnectTimeout=8'
        common = ['-av', '--partial', '--checksum', '-e', ssh_command]
        if self.transfer_direction.currentIndex() == 0:
            run = self._select_run('Select a run to upload')
            if run is None:
                return
            source = f'{run}/'
            destination = f'{host}:{remote_path}/{run.name}/'
            description = f'Upload {run.name} to {host}'
        else:
            run_name = self.remote_run_input.text().strip()
            if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.-]{0,127}', run_name):
                QMessageBox.warning(
                    self,
                    'Invalid run name',
                    'Enter the exact remote run-folder name.',
                )
                return
            local_run = self.runs_dir / run_name
            if local_run.exists():
                answer = QMessageBox.warning(
                    self,
                    'Merge with local run?',
                    f'{local_run} exists. Continue without deleting local files?',
                    QMessageBox.Yes | QMessageBox.Cancel,
                    QMessageBox.Cancel,
                )
                if answer != QMessageBox.Yes:
                    return
            local_run.mkdir(parents=True, exist_ok=True)
            source = f'{host}:{remote_path}/{run_name}/'
            destination = f'{local_run}/'
            description = f'Download {run_name} from {host}'
        answer = QMessageBox.question(
            self,
            'Confirm run transfer',
            f'{description}? SSH keys must already be configured.',
            QMessageBox.Yes | QMessageBox.Cancel,
            QMessageBox.Cancel,
        )
        if answer != QMessageBox.Yes:
            return
        self._start_process(
            'transfer',
            'rsync',
            [*common, source, destination],
        )

    def _run_git(self, arguments):
        try:
            result = subprocess.run(
                ['git', '-C', str(self.workspace), *arguments],
                capture_output=True,
                check=False,
                text=True,
                timeout=120,
            )
        except (OSError, subprocess.TimeoutExpired) as exc:
            self.output.appendPlainText(f'Git failed: {exc}')
            return None
        combined = '\n'.join(
            part.strip() for part in (result.stdout, result.stderr) if part.strip()
        )
        if combined:
            self.output.appendPlainText(combined)
        return result

    def download_code(self):
        status = self._run_git(['status', '--porcelain'])
        if status is None or status.returncode != 0:
            return
        if status.stdout.strip():
            QMessageBox.warning(
                self,
                'Local changes present',
                'Code download is blocked until local changes are committed or '
                'otherwise handled. No files were changed.',
            )
            return
        answer = QMessageBox.question(
            self,
            'Download code?',
            'Run git pull --ff-only from origin for the current branch?',
            QMessageBox.Yes | QMessageBox.Cancel,
            QMessageBox.Cancel,
        )
        if answer != QMessageBox.Yes:
            return
        result = self._run_git(['pull', '--ff-only'])
        if result is not None:
            self.statusBar().showMessage(
                'Code download complete' if result.returncode == 0
                else 'Code download failed; see output'
            )

    def upload_code(self):
        message = self.commit_message_input.text().strip()
        if not message:
            QMessageBox.warning(
                self,
                'Commit message required',
                'Enter a concise Git commit message before uploading code.',
            )
            return
        staged = self._run_git(['diff', '--cached', '--name-only'])
        if staged is None or staged.returncode != 0:
            return

        def allowed(path):
            return (
                path == '.gitignore'
                or path.startswith('src/robot_run_manager/')
            )
        unexpected = [
            path for path in staged.stdout.splitlines() if not allowed(path)
        ]
        if unexpected:
            QMessageBox.critical(
                self,
                'Unrelated staged changes',
                'Upload is blocked because unrelated files are staged:\n'
                + '\n'.join(unexpected),
            )
            return
        answer = QMessageBox.question(
            self,
            'Commit and upload utility?',
            'Stage only .gitignore and src/robot_run_manager, commit them, then '
            'push the current branch to origin?',
            QMessageBox.Yes | QMessageBox.Cancel,
            QMessageBox.Cancel,
        )
        if answer != QMessageBox.Yes:
            return
        add_result = self._run_git([
            'add', '--', '.gitignore', 'src/robot_run_manager',
        ])
        if add_result is None or add_result.returncode != 0:
            return
        commit_result = self._run_git(['commit', '-m', message])
        if commit_result is None or commit_result.returncode != 0:
            return
        push_result = self._run_git(['push', 'origin', 'HEAD'])
        if push_result is not None:
            self.statusBar().showMessage(
                'Code uploaded to origin' if push_result.returncode == 0
                else 'Push failed; commit remains local'
            )

    def view_logs(self):
        log_dir = self.workspace / 'log'
        log_dir.mkdir(parents=True, exist_ok=True)
        run = self._default_log_run()
        flag = self._latest_log_flag(run)
        anchor = self._log_anchor_time(run, flag)
        ros_logs = self._logs_near_time(anchor)
        report = log_dir / 'latest_run_log_context.txt'
        self._write_log_context_report(report, run, flag, ros_logs, anchor)
        self._open_log_report(report, flag)
        label = run.name if run is not None else 'latest ROS session'
        suffix = f' at flag "{flag["identifier"]}"' if flag else ''
        self.statusBar().showMessage(f'Viewing {label}{suffix}')

    def _open_log_report(self, report, flag):
        dialog = QDialog(self)
        dialog.setWindowTitle('Run Log Viewer')
        dialog.resize(1100, 760)
        layout = QVBoxLayout(dialog)
        location = QLabel(f'Focused report: {report}')
        location.setTextInteractionFlags(Qt.TextSelectableByMouse)
        layout.addWidget(location)
        search_row = QHBoxLayout()
        search_row.addWidget(QLabel('Find:'))
        search = QLineEdit()
        search.setPlaceholderText('log flag, warning, node, or timestamp')
        if flag:
            search.setText(flag.get('identifier', ''))
        search_row.addWidget(search, 1)
        find_next = QPushButton('Find Next')
        search_row.addWidget(find_next)
        open_folder = QPushButton('Open Log Folder')
        search_row.addWidget(open_folder)
        layout.addLayout(search_row)
        viewer = QPlainTextEdit()
        viewer.setReadOnly(True)
        viewer.setMaximumBlockCount(20000)
        viewer.setPlainText(report.read_text(encoding='utf-8', errors='replace'))
        layout.addWidget(viewer, 1)

        def find_text():
            term = search.text()
            if not term:
                return
            if not viewer.find(term):
                cursor = viewer.textCursor()
                cursor.movePosition(QTextCursor.Start)
                viewer.setTextCursor(cursor)
                viewer.find(term)

        find_next.clicked.connect(find_text)
        search.returnPressed.connect(find_text)
        open_folder.clicked.connect(
            lambda: subprocess.Popen(['xdg-open', str(report.parent)])
        )
        dialog.finished.connect(lambda: setattr(self, 'log_viewer_dialog', None))
        self.log_viewer_dialog = dialog
        dialog.show()
        if flag:
            find_text()

    def _default_log_run(self):
        if self.active_run is not None:
            return self.active_run
        runs_dir = self.runs_dir
        candidates = [
            path.parent for path in runs_dir.glob('*/metadata.json')
        ] if runs_dir.is_dir() else []
        return max(candidates, key=lambda path: path.stat().st_mtime) \
            if candidates else None

    def _latest_log_flag(self, run):
        flags_path = self.workspace / 'log/user_log_flags.csv'
        if not flags_path.is_file():
            return None
        with flags_path.open(newline='', encoding='utf-8') as stream:
            rows = list(csv.DictReader(stream))
        if run is not None:
            matching = [row for row in rows if row.get('active_run') == str(run)]
            return matching[-1] if matching else None
        return rows[-1] if rows else None

    @staticmethod
    def _log_anchor_time(run, flag):
        if flag and flag.get('utc_timestamp'):
            try:
                return datetime.fromisoformat(flag['utc_timestamp']).timestamp()
            except ValueError:
                pass
        if run is not None:
            return run.stat().st_mtime
        launch_dirs = list((Path.home() / '.ros/log').glob('20*'))
        return max(path.stat().st_mtime for path in launch_dirs) \
            if launch_dirs else datetime.now().timestamp()

    @staticmethod
    def _logs_near_time(anchor):
        ros_log_dir = Path.home() / '.ros/log'
        candidates = [
            path for path in ros_log_dir.glob('*.log')
            if path.is_file() and abs(path.stat().st_mtime - anchor) <= 3600
        ]
        return sorted(
            candidates,
            key=lambda path: abs(path.stat().st_mtime - anchor),
        )[:16]

    @staticmethod
    def _write_log_context_report(report, run, flag, logs, anchor):
        lines = [
            'ROBOT RUN LOG CONTEXT',
            f'Run: {run if run is not None else "latest ROS session"}',
            f'Anchor time: {datetime.fromtimestamp(anchor).astimezone().isoformat()}',
        ]
        if flag:
            lines.extend([
                f'Flag: {flag.get("identifier", "")}',
                f'Flag UTC: {flag.get("utc_timestamp", "")}',
                f'Flag ROS nanoseconds: {flag.get("ros_time_nanoseconds", "")}',
            ])
        else:
            lines.append('Flag: none; showing context near the latest run activity')
        lines.append('')
        timestamp_pattern = re.compile(r'\[(\d{10}(?:\.\d+)?)\]')
        for path in logs:
            try:
                source_lines = path.read_text(
                    encoding='utf-8', errors='replace'
                ).splitlines()
            except OSError:
                continue
            timed = []
            for index, line in enumerate(source_lines):
                match = timestamp_pattern.search(line)
                if match:
                    timed.append((abs(float(match.group(1)) - anchor), index))
            center = min(timed)[1] if timed else max(0, len(source_lines) - 20)
            start = max(0, center - 12)
            end = min(len(source_lines), center + 13)
            lines.extend([
                '=' * 72,
                f'{path.name}  (lines {start + 1}-{end})',
                '=' * 72,
                *source_lines[start:end],
                '',
            ])
        report.write_text('\n'.join(lines) + '\n', encoding='utf-8')

    def flag_and_open_logs(self):
        identifier, accepted = QInputDialog.getText(
            self,
            'Flag logs',
            'Identifier for this point in the logs:',
        )
        identifier = identifier.strip()
        if not accepted:
            return
        if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_. -]{0,79}', identifier):
            QMessageBox.warning(
                self,
                'Invalid log identifier',
                'Use 1–80 letters, numbers, spaces, periods, underscores, or hyphens.',
            )
            return
        log_dir = self.workspace / 'log'
        log_dir.mkdir(parents=True, exist_ok=True)
        flags_path = log_dir / 'user_log_flags.csv'
        new_file = not flags_path.exists()
        with flags_path.open('a', newline='', encoding='utf-8') as stream:
            writer = csv.writer(stream)
            if new_file:
                writer.writerow([
                    'utc_timestamp', 'ros_time_nanoseconds', 'identifier',
                    'active_run', 'managed_processes',
                ])
            writer.writerow([
                self._utc_now(),
                self.ros_node.get_clock().now().nanoseconds,
                identifier,
                str(self.active_run or ''),
                self.process_label.text(),
            ])
        if self.active_run is not None and self._is_running('recording'):
            events_path = self.active_run / 'events.csv'
            with events_path.open('a', newline='', encoding='utf-8') as stream:
                csv.writer(stream).writerow([
                    self._utc_now(),
                    self.ros_node.get_clock().now().nanoseconds,
                    f'log_flag:{identifier}',
                    self.operator_input.text().strip(),
                    self.scenario_input.text().strip(),
                ])
        self.output.appendPlainText(
            f'Log flag written: {identifier} ({flags_path})'
        )
        self.statusBar().showMessage(f'Logs flagged: {identifier}')
        self.view_logs()

    def rebuild_and_restart_manager(self):
        """Build the workspace after this process exits, then relaunch it."""
        active = [name for name in self.processes if self._is_running(name)]
        if active:
            QMessageBox.warning(
                self,
                'Managed processes are active',
                'Stop these processes before rebuilding: '
                + ', '.join(active),
            )
            return
        answer = QMessageBox.question(
            self,
            'Rebuild and restart?',
            'Save settings, close this Manager, rebuild the complete ROS '
            'workspace, and automatically open the updated Manager?',
            QMessageBox.Yes | QMessageBox.Cancel,
            QMessageBox.Yes,
        )
        if answer != QMessageBox.Yes or not self._save_configuration():
            return
        script = (
            self.workspace
            / 'src/robot_run_manager/scripts/rebuild_and_restart.sh'
        )
        if not script.is_file():
            self.lidar_kill_pending = False
            QMessageBox.critical(
                self,
                'Rebuild unavailable',
                'The rebuild script is missing.',
            )
            return
        rebuild_log = self.workspace / 'log/manager_rebuild.log'
        rebuild_log.parent.mkdir(parents=True, exist_ok=True)
        try:
            with rebuild_log.open('a', encoding='utf-8') as output:
                output.write(f'\n--- rebuild requested {self._utc_now()} ---\n')
                output.flush()
                subprocess.Popen(
                    [
                        'bash', str(script), str(self.workspace),
                        str(os.getpid()),
                    ],
                    cwd=self.workspace,
                    stdout=output,
                    stderr=subprocess.STDOUT,
                    stdin=subprocess.DEVNULL,
                    start_new_session=True,
                )
        except OSError as error:
            QMessageBox.critical(self, 'Could not start rebuild', str(error))
            return
        self.statusBar().showMessage('Closing for workspace rebuild')
        QTimer.singleShot(250, self.close)

    def install_desktop_launcher(self):
        answer = QMessageBox.question(
            self,
            'Install desktop launcher?',
            'Create or refresh the Robot Run Manager desktop icon and startup '
            'wrapper for this workspace?',
            QMessageBox.Yes | QMessageBox.Cancel,
            QMessageBox.Yes,
        )
        if answer != QMessageBox.Yes:
            return
        try:
            from robot_run_manager.desktop import main as install_launcher
            result = install_launcher()
        except OSError as exc:
            QMessageBox.critical(
                self,
                'Launcher installation failed',
                str(exc),
            )
            return
        if result == 0:
            launcher = Path.home() / 'Desktop/Robot Run Manager.desktop'
            compact_launcher = Path.home() / 'Desktop/RobotRunManager.desktop'
            self.output.appendPlainText(
                'Desktop launchers installed: '
                f'{launcher}, {compact_launcher}'
            )
            QMessageBox.information(
                self,
                'Desktop launchers installed',
                'Launchers created at:\n'
                f'{launcher}\n{compact_launcher}\n\n'
                'If Ubuntu asks, right-click either one and select '
                'Allow Launching.',
            )

    def _git_revision(self):
        try:
            result = subprocess.run(
                ['git', '-C', str(self.workspace), 'rev-parse', 'HEAD'],
                capture_output=True,
                check=False,
                text=True,
                timeout=3,
            )
            return result.stdout.strip() if result.returncode == 0 else None
        except (OSError, subprocess.TimeoutExpired):
            return None

    @staticmethod
    def _utc_now():
        return datetime.now(timezone.utc).isoformat()

    def _write_metadata(self):
        if self.active_run is None or self.run_metadata is None:
            return
        metadata_path = self.active_run / 'metadata.json'
        temporary_path = self.active_run / 'metadata.json.tmp'
        temporary_path.write_text(
            json.dumps(self.run_metadata, indent=2, sort_keys=True) + '\n',
            encoding='utf-8',
        )
        temporary_path.replace(metadata_path)

    def _capture_calibration(self, run_dir):
        calibration_dir = run_dir / 'calibration'
        calibration_dir.mkdir()
        sources = {
            'active_nav2_params.yaml': os.environ.get(
                'ROBOT_RUN_MANAGER_ACTIVE_NAV2_PARAMS'
            ),
            'nav2_params.yaml': (
                'src/create_robot/create_driver/config/nav2_params.yaml'
            ),
            'nav2_params_sim.yaml': (
                'src/create_robot/create_driver/config/nav2_params_sim.yaml'
            ),
            'mapper_params_online_async.yaml': (
                'src/create_robot/create_driver/config/'
                'mapper_params_online_async.yaml'
            ),
            'rectangular_robot_demo.launch.py': (
                'src/create2_demo/launch/rectangular_robot_demo.launch.py'
            ),
            'simulation_map.yaml': (
                'src/create2_demo/maps/Sim_Map.yaml'
            ),
            'simulation_map.pgm': (
                'src/create2_demo/maps/Sim_Map.pgm'
            ),
            'wheel_odometry_covariance.yaml': 'src/create_robot/create_driver/config/wheel_odometry_covariance.yaml',
            'ekf_d455.yaml': 'src/create_robot/create_driver/config/ekf_d455.yaml',
            'realsense_d455.launch.py': 'src/create_robot/create_driver/launch/realsense_d455.launch.py',
            'ekf_wheel_only.yaml': 'src/create_robot/create_driver/config/ekf_wheel_only.yaml',
            'd455_mount.urdf.xacro': 'src/create_robot/create_description/urdf/d455_mount.urdf.xacro',
            'ekf_odom_imu.yaml': 'src/create_robot/create_driver/config/ekf_odom_imu.yaml',
            'twist_mux_topics.yaml': 'src/create_robot/create_driver/config/twist_mux_topics.yaml',
            'simulation_robot.urdf.xacro': 'src/create2_demo/urdf/rectangular_robot.urdf.xacro',
            'lidar.urdf.xacro': 'src/create_robot/create_description/urdf/lidar.urdf.xacro',
            'robot.urdf.xacro': (
                'src/create_robot/create_description/urdf/'
                'rectangular_robot.urdf.xacro'
            ),
        }
        captured = []
        for destination_name, relative_source in sources.items():
            if not relative_source:
                continue
            source = Path(relative_source)
            if not source.is_absolute():
                source = self.workspace / relative_source
            if source.is_file():
                shutil.copy2(source, calibration_dir / destination_name)
                captured.append(destination_name)
        return captured

    def start_recording(self):
        if not self.preflight_passed or self._is_running('recording'):
            return
        rgbd = self.rgbd_capture.isChecked()
        if rgbd:
            required = (
                '/camera/d455/color/image_raw', '/camera/d455/depth/image_rect_raw',
                '/camera/d455/color/camera_info', '/camera/d455/depth/camera_info')
            missing = [topic for topic in required
                       if not self.ros_node.get_publishers_info_by_topic(topic)]
            if missing:
                self.output.appendPlainText(
                    'RGB-D capture cannot start: missing publishers: ' + ', '.join(missing)
                    + '. Start the camera stack with RGB-D capture selected first.')
                return
        runs_dir = self.runs_dir
        runs_dir.mkdir(parents=True, exist_ok=True)
        run_id = datetime.now().astimezone().strftime('%Y-%m-%d-%H%M%S')
        run_dir = runs_dir / run_id
        suffix = 1
        while run_dir.exists():
            run_dir = runs_dir / f'{run_id}-{suffix:02d}'
            suffix += 1
        run_dir.mkdir()
        lightweight = self.lightweight_recording.isChecked()
        topics = recording_topics(RECORD_TOPICS, lightweight, rgbd)
        (run_dir / 'logs').mkdir()
        qos_path = write_qos(run_dir)
        calibration_files = self._capture_calibration(run_dir)

        events_path = run_dir / 'events.csv'
        with events_path.open('w', newline='', encoding='utf-8') as stream:
            writer = csv.writer(stream)
            writer.writerow([
                'utc_timestamp',
                'ros_time_nanoseconds',
                'event',
                'operator',
                'scenario',
            ])

        self.active_run = run_dir
        self.run_metadata = {
            'schema_version': 1,
            'logging': {
                'directory': 'logs',
                'health_topic': HEALTH_TOPIC,
                'hardware_topic': HARDWARE_TOPIC,
                'hardware_inventory_topic': INVENTORY_TOPIC,
                'hardware_schema_version': 2,
                'hardware_interval_s': 1.0,
                'gpu_interval_s': 2.0,
                'hardware_inventory_file': 'logs/hardware_inventory.json',
                'hardware_detail_file': 'logs/resources.jsonl',
                'hardware_summary_file': 'logs/hardware_summary.json',
                'managed_processes_at_start': {
                    name: pid_identity(process.processId())
                    for name, process in self.processes.items()
                    if process.state() != QProcess.NotRunning
                },
                'qos_overrides': 'recording_qos.yaml',
                'rosout_policy': 'best_effort/volatile; all received severities',
                'console_scope': 'manager-launched processes during recording only',
                'observer_process': f'recording_observer_{run_dir.name}',
            },
            'run_id': run_dir.name,
            'status': 'recording',
            'started_utc': self._utc_now(),
            'ended_utc': None,
            'hostname': socket.gethostname(),
            'machine_role': self.role_selector.currentText(),
            'operator': self.operator_input.text().strip(),
            'scenario': self.scenario_input.text().strip(),
            'ros_distro': os.environ.get('ROS_DISTRO'),
            'git_revision': self._git_revision(),
            'topics_requested': topics,
            'recording_profile': ('lightweight' if lightweight else 'visualization') + ('+rgbd' if rgbd else ''),
            'rgbd_capture': rgbd,
            'd455_navigation_requested': self.d455_navigation.isChecked(),
            'rgbd_reconstruction': {
                'images': 'native color and rectified metric depth',
                'alignment': 'offline using camera_info and optical-frame TF',
                'pointcloud_recorded': False,
                'live_navigation_cloud': '/camera/d455/navigation/points',
            },
            'bag_directory': 'bag',
            'events_file': 'events.csv',
            'calibration_files': calibration_files,
            'runtime_configuration_directory': 'calibration/runtime',
        }
        self._write_metadata()
        self.run_label.setText(f'Active run: {run_dir}')
        self._start_process(
            f'recording_observer_{run_dir.name}', 'python3',
            ['-m', 'robot_run_manager.recording_logging', str(run_dir / 'logs')],
        )
        self._start_process(
            'recording',
            'ros2',
            [
                'bag', 'record',
                '-o', str(run_dir / 'bag'),
                '--include-hidden-topics',
                '--qos-profile-overrides-path', str(qos_path),
                *topics,
            ],
        )
        self._start_process(
            f'configuration_snapshot_{run_dir.name}', 'python3',
            ['-m', 'robot_run_manager.recording_snapshot',
             str(run_dir / 'calibration' / 'runtime')],
        )

    def stop_recording(self):
        process = self.processes.get('recording')
        if process is None or process.state() == QProcess.NotRunning:
            return
        self.output.appendPlainText('Stopping recording cleanly...')
        try:
            os.kill(process.processId(), signal.SIGINT)
        except (OSError, ProcessLookupError):
            process.terminate()
        QTimer.singleShot(5000, lambda p=process: self._kill_if_running(p))

    def _finalize_recording(self, exit_code):
        if self.run_metadata is None:
            return
        self.run_metadata['status'] = (
            'complete' if exit_code == 0 else 'incomplete'
        )
        self.run_metadata['ended_utc'] = self._utc_now()
        self.run_metadata['recorder_exit_code'] = exit_code
        observer_name = self.run_metadata['logging']['observer_process']
        self.run_metadata['logging']['observer_running_at_recorder_exit'] = self._is_running(observer_name)
        self._request_stop(observer_name)
        self._write_metadata()
        completed_run = self.active_run
        if self.run_metadata.get('rgbd_capture'):
            self._start_process(
                f'rgbd_audit_{completed_run.name}', 'python3',
                ['-m', 'robot_run_manager.rgbd_audit', str(completed_run)])
        self.active_run = None
        self.run_metadata = None
        self.run_label.setText(f'Last run: {completed_run}')
        if self.close_pending:
            QTimer.singleShot(0, self.close)

    def mark_event(self, event_name):
        if self.active_run is None or not self._is_running('recording'):
            return
        events_path = self.active_run / 'events.csv'
        with events_path.open('a', newline='', encoding='utf-8') as stream:
            writer = csv.writer(stream)
            writer.writerow([
                self._utc_now(),
                self.ros_node.get_clock().now().nanoseconds,
                event_name.lower().replace(' ', '_'),
                self.operator_input.text().strip(),
                self.scenario_input.text().strip(),
            ])
        self.output.appendPlainText(f'Event marked: {event_name}')
        self.statusBar().showMessage(f'Event marked: {event_name}')

    def _confirm_motion_test(self, test_name, command_description):
        answer = QMessageBox.warning(
            self,
            f'Start {test_name}?',
            f'This will command robot motion: {command_description}.\n\n'
            'Confirm the robot has clear space and the physical emergency '
            'stop is within reach.',
            QMessageBox.Yes | QMessageBox.Cancel,
            QMessageBox.Cancel,
        )
        return answer == QMessageBox.Yes

    def _mark_calibration_event(self, event_name):
        if self.active_run is None or not self._is_running('recording'):
            return
        self.mark_event(event_name)

    def _calibration_command_topic(self):
        return '/cmd_vel_calibration' if self._is_real_robot_role() else '/cmd_vel'

    def start_linear_calibration(self):
        if self._is_real_robot_role() and (
                self.drive_state is None or time.monotonic() - self.drive_state_received > .5 or
                self.drive_state.get('state') != 'ARMED' or self.drive_state.get('mode') != 'calibration'):
            QMessageBox.warning(self, 'Drive disarmed', 'Select calibration mode, reset, and arm drive first.')
            return
        if self._is_running('linear_calibration'):
            return
        distance, accepted = QInputDialog.getDouble(
            self, 'Encoder-balanced forward calibration',
            'Forward distance (encoder metres):', 1.0, 0.1, 5.0, 2,
        )
        if not accepted:
            return
        topic = self._calibration_command_topic()
        if not self._confirm_motion_test(
            'encoder-balanced forward calibration',
            f'{distance:.2f} encoder metres forward, targeting 0.08 m/s measured '
            'wheel speed, with left/right encoder balancing. Physical distance '
            'must be measured independently; equal encoder travel cannot prevent slip',
        ):
            return
        self._mark_calibration_event(
            f'Linear Calibration Start topic={topic} target_distance={distance:.3f} '
            'feedback=individual_wheel_encoders'
        )
        arguments = [
            'run', 'robot_run_manager', 'linear_calibration',
            '--linear-speed', '0.08', '--target-distance', str(distance),
            '--topic', topic,
        ]
        if self._is_real_robot_role():
            arguments.append('--physical')
        self._start_process('linear_calibration', 'ros2', arguments)

    def start_angular_calibration(self):
        if self._is_real_robot_role() and (
                self.drive_state is None or time.monotonic() - self.drive_state_received > .5 or
                self.drive_state.get('state') != 'ARMED' or self.drive_state.get('mode') != 'calibration'):
            QMessageBox.warning(self, 'Drive disarmed', 'Select calibration mode, reset, and arm drive first.')
            return
        if self._is_running('angular_calibration'):
            return
        topic = self._calibration_command_topic()
        if not self._confirm_motion_test(
            'angular calibration',
            f'{topic}.angular.z = 0.05 rad/s until /odom reports 4.0 rad',
        ):
            return
        self._mark_calibration_event(
            f'Angular Calibration Start topic={topic} target_yaw=4.0'
        )
        self._start_process(
            'angular_calibration',
            'ros2',
            [
                'run', 'robot_run_manager', 'angular_calibration',
                '--angular-speed', '0.05',
                '--target-yaw', '4.0',
                '--duration', '20.0',
                '--topic', topic,
            ],
        )

    def _analyze_physics_calibration(self, title, expected_argument, expected):
        run = self._select_run(title)
        if run is None:
            return
        self._start_process(
            'physics_analysis',
            'ros2',
            [
                'run', 'robot_run_manager', 'analyze_physics_bag',
                str(run),
                expected_argument,
                expected,
                '--write-summary',
            ],
        )
        self.output.appendPlainText(f'Analyzing physics calibration: {run}')

    def analyze_linear_calibration(self):
        distance, accepted = QInputDialog.getDouble(
            self, 'Measured calibration distance',
            'Independently measured physical distance (metres):', 1.0, 0.01, 20.0, 3,
        )
        if not accepted:
            return
        self._analyze_physics_calibration(
            'Select a linear calibration run', '--expected-distance', str(distance),
        )

    def analyze_angular_calibration(self):
        self._analyze_physics_calibration(
            'Select an angular calibration run',
            '--expected-yaw',
            '4.0',
        )

    def _begin_zero_velocity_burst(self):
        self.stop_publish_count = 0
        self.stop_timer.start()
        self._publish_stop()

    def _publish_stop(self):
        self._send_drive_stop(True)
        if not self._is_real_robot_role():
            self.cmd_vel_publisher.publish(Twist())
        self.stop_publish_count += 1
        if self.stop_publish_count >= 20:
            self.stop_timer.stop()

    def emergency_stop(self):
        self.lidar_always.setChecked(False)
        self.lidar_pending.clear()
        self._begin_zero_velocity_burst()
        for name in list(self.processes):
            if name == 'recording':
                self.stop_recording()
            elif name != 'lidar':
                self._request_stop(name)
        if self._is_running('lidar'):
            self.lidar.sleep()
        self.output.appendPlainText(
            'EMERGENCY STOP: latching physical drive stop and stopping all '
            'GUI-managed processes. Use the physical stop for assured isolation.'
        )
        self.statusBar().showMessage('EMERGENCY STOP ACTIVATED')
        self.notice.setStyleSheet(
            'background: #f8d7da; border: 2px solid #b00020; padding: 8px; '
            'font-weight: bold;'
        )

    def kill_ros_processes(self):
        if self.lidar_kill_pending or self._is_running('kill_ros'):
            return
        answer = QMessageBox.critical(
            self,
            'Kill all ROS processes?',
            'This publishes zero velocity, requests lidar motor stop, then force-kills ROS 2, Gazebo, '
            'RViz, Nav2, SLAM, teleop, and robot-driver processes for '
            'this user session. The lidar driver stays running to hold its motor stopped. '
            'The GUI will remain open. Continue?',
            QMessageBox.Yes | QMessageBox.Cancel,
            QMessageBox.Cancel,
        )
        if answer != QMessageBox.Yes:
            return
        self.lidar_pending.clear()
        self.lidar_always.setChecked(False)
        self.lidar_auto_attempted = True
        self._cancel_scan_preflight()
        self.preflight_passed = False
        self.lidar_kill_pending = True
        self.lidar_kill_hold = True
        self._begin_zero_velocity_burst()
        self.output.appendPlainText(
            'KILL ROS: sending zero velocity and requesting lidar motor stop before cleanup.'
        )
        self.lidar_kill_future = None
        self.lidar_kill_deadline = time.monotonic() + 5.0
        QTimer.singleShot(750, self._stop_lidar_before_kill)

    def _stop_lidar_before_kill(self):
        if time.monotonic() >= self.lidar_kill_deadline:
            self.output.appendPlainText(
                'LiDAR stop timed out; motor stop is unconfirmed. Continuing ROS cleanup.')
            if self.lidar_kill_future is not None:
                self.lidar_kill_future.cancel()
            self._run_kill_ros_script()
            return
        # Let any earlier motor command finish before sending the final stop.
        if self.lidar.future is not None and not self.lidar.future.done():
            QTimer.singleShot(50, self._stop_lidar_before_kill)
            return
        if self.lidar_kill_future is None and self.lidar.stop_client.service_is_ready():
            self.lidar_label.setText('LiDAR: STOPPING')
            self.lidar_kill_future = self.lidar.stop_client.call_async(Empty.Request())
        if self.lidar_kill_future is not None and self.lidar_kill_future.done():
            try:
                self.lidar_kill_future.result()
            except Exception as exc:
                self.output.appendPlainText(f'LiDAR stop failed: {exc}; continuing cleanup.')
            else:
                self.output.appendPlainText(
                    'LiDAR motor stop acknowledged; retaining its driver so the motor stays stopped.')
                self.lidar.future = None
                self.lidar.command = None
                self.lidar.state = 'ASLEEP'
                self.lidar.idle_since = None
                self.lidar_label.setText('LiDAR: ASLEEP (driver retained)')
            self._run_kill_ros_script()
            return
        QTimer.singleShot(50, self._stop_lidar_before_kill)

    def _run_kill_ros_script(self):
        script = (
            self.workspace
            / 'src/create_robot/create_driver/scripts/kill_robot_stack.sh'
        )
        if not script.is_file():
            self.lidar_kill_pending = False
            QMessageBox.critical(
                self,
                'Cleanup script missing',
                f'Cannot find {script}',
            )
            return
        self._start_process('kill_ros', 'bash', [str(script)],
                            environment={'PRESERVE_LIDAR': '1'})
        self.statusBar().showMessage('Force-stopping ROS processes')

    def open_rviz(self):
        config = replay_rviz_config(self.workspace)
        arguments = ['-d', str(config)] if config.is_file() else []
        arguments.extend(['--ros-args', '-p', 'use_sim_time:=true'])
        self._start_process('rviz', 'rviz2', arguments)

    def open_gazebo(self):
        if (
            self._is_running('simulation')
            and self.gazebo_gui_switch.isChecked()
            and not self._is_running('gazebo_client')
        ):
            plugin = (
                self.workspace / 'install/create2_demo/lib/'
                'libgazebo_fps_limiter.so'
            )
            arguments = (
                ['--gui-client-plugin', str(plugin)] if plugin.is_file() else []
            )
            self._start_process(
                'gazebo_client',
                'gzclient',
                arguments,
                environment={
                    'ROBOT_GAZEBO_GUI_FPS':
                    self.gazebo_fps_selector.currentText(),
                },
            )

    def _finish_lidar_close(self):
        if self.lidar.future is not None:
            QTimer.singleShot(100, self._finish_lidar_close)
            return
        self.lidar.sleep()
        QTimer.singleShot(4200, self._complete_lidar_close)

    def _complete_lidar_close(self):
        if self.lidar.state != 'ASLEEP':
            self.output.appendPlainText('LiDAR shutdown: motor stop could not be confirmed; check hardware.')
        self.lidar_close_ready = True
        self.close()

    def closeEvent(self, event):
        self.level_timer.stop()
        self._cancel_scan_preflight()
        if self._is_running('recording'):
            if self.close_pending:
                event.ignore()
                return
            answer = QMessageBox.question(
                self,
                'Recording is active',
                'Stop the active recording and close?',
                QMessageBox.Yes | QMessageBox.Cancel,
                QMessageBox.Cancel,
            )
            if answer != QMessageBox.Yes:
                event.ignore()
                return
            self.close_pending = True
            self.stop_recording()
            event.ignore()
            return
        if self._is_running('lidar') and not self.lidar_close_ready:
            event.ignore()
            if not self.lidar_closing:
                self.lidar_closing = True
                self.lidar_pending.clear()
                self._begin_zero_velocity_burst()
                for name in list(self.processes):
                    if name not in ('recording', 'lidar'):
                        self._request_stop(name)
                # Finish any in-flight request before issuing the final stop.
                self._finish_lidar_close()
            return
        if any([
            self._is_running('robot'),
            self._is_running('mapping'),
            self._is_running('autonomous_exploration'),
            self._is_running('wandering_mapper'),
            self._is_running('wall_follower'),
        ]):
            self._begin_zero_velocity_burst()
        for name in list(self.processes):
            if name != 'recording':
                self._request_stop(name)
        # With no managed LiDAR, Qt can exit before the group cleanup timer fires.
        if self._is_running('level_camera'):
            camera = self.processes['level_camera']
            if not camera.waitForFinished(3000):
                self._kill_if_running(camera)
        if self._save_configuration():
            self.output.appendPlainText('Configuration settings saved.')
        self.behavior_tree_timer.stop()
        self.ros_spin_timer.stop()
        self.supervisor_tree.shutdown()
        event.accept()


def main(args=None):
    rclpy.init(args=None)
    ros_node = rclpy.create_node('robot_run_manager_gui')
    app = QApplication(args if args is not None else sys.argv)
    window = RunManagerWindow(ros_node)
    window.show()
    result = app.exec_()
    ros_node.destroy_node()
    rclpy.shutdown()
    return result


if __name__ == '__main__':
    sys.exit(main())
