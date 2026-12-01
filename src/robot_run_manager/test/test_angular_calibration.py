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

from robot_run_manager.angular_calibration import parse_args


def test_angular_calibration_defaults_match_plan():
    args = parse_args([])
    assert args.angular_speed == 0.05
    assert args.duration == 20.0
    assert args.target_yaw == 4.0
    assert args.topic == '/cmd_vel_calibration'
    assert args.odom_topic == '/odom'
    assert args.preroll == 1.0


def test_angular_calibration_accepts_custom_command_topic():
    args = parse_args([
        '--angular-speed', '0.2',
        '--duration', '5',
        '--target-yaw', '1.5',
        '--topic', '/cmd_vel_navigation',
        '--odom-topic', '/odometry/filtered',
        '--preroll', '0.25',
    ])
    assert args.angular_speed == 0.2
    assert args.duration == 5.0
    assert args.target_yaw == 1.5
    assert args.topic == '/cmd_vel_navigation'
    assert args.odom_topic == '/odometry/filtered'
    assert args.preroll == 0.25
