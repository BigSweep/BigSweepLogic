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

from pathlib import Path

from robot_run_manager.main import (
    ACTION_GROUPS,
    ACTION_TOOLTIPS,
    IMPLEMENTED_ACTIONS,
    TUNING_VARIABLES,
    RECORD_TOPICS,
    bag_records_clock,
    default_runs_dir,
    find_autonomy_workspace,
    replay_bag_arguments,
    navigate_to_pose_server_ready_command,
    replay_qos_overrides_text,
    replay_robot_description_command,
    replay_robot_description_xacro,
    replay_rviz_config,
)


def test_every_implemented_action_has_a_button():
    buttons = {
        action
        for actions in ACTION_GROUPS.values()
        for action in actions
    }
    assert IMPLEMENTED_ACTIONS <= buttons
    assert buttons == set(ACTION_TOOLTIPS)
    assert all(ACTION_TOOLTIPS.values())
    assert 'Start Wandering Mapper' not in buttons
    assert 'Stop Wandering Mapper' not in buttons
    assert 'Start Wall Follower' not in buttons
    assert 'Stop Wall Follower' not in buttons
    assert {'Start Xbox Teleop', 'Stop Xbox Teleop'} <= buttons
    assert {
        'Start Demo Bringup',
        'Start Demo Loop',
        'Stop Demo Bringup',
    } <= buttons
    assert {
        'Linear Calibration Test',
        'Analyze Linear Test',
        'Angular Calibration Test',
        'Analyze Angular Test',
    } <= set(ACTION_GROUPS['Collect real runs'])
    assert {
        'Start Autonomous Exploration',
        'Pause Exploration',
        'Resume Exploration',
        'Stop Autonomous Exploration',
        'Exploration E-Stop',
        'Clear Exploration E-Stop',
    } <= buttons


def test_autonomy_workspace_discovery(tmp_path, monkeypatch):
    launch = (
        tmp_path / 'src/create_robot/create_driver/launch'
        / 'autonomous_exploration.launch.py'
    )
    launch.parent.mkdir(parents=True)
    launch.write_text('')
    monkeypatch.setenv('BIGSWEEP_WORKSPACE', str(tmp_path))
    assert find_autonomy_workspace(Path('/missing')) == tmp_path


def test_default_runs_dir_uses_workspace(tmp_path, monkeypatch):
    package = tmp_path / 'src/robot_run_manager/package.xml'
    package.parent.mkdir(parents=True)
    package.touch()
    monkeypatch.setenv('ROBOT_WORKSPACE', str(tmp_path))
    monkeypatch.delenv('ROBOT_RUNS_DIR', raising=False)
    assert default_runs_dir() == tmp_path / 'runs'
    monkeypatch.setenv('ROBOT_RUNS_DIR', str(tmp_path / 'external'))
    assert default_runs_dir() == tmp_path / 'external'


def test_tuning_variables_have_safe_ranges_and_descriptions():
    assert TUNING_VARIABLES
    for specification in TUNING_VARIABLES.values():
        name, group, minimum, maximum, default, decimals, description = specification
        assert name and group and description
        assert minimum <= default <= maximum
        assert decimals in (0, 1, 2)


def test_recording_topics_include_nav2_failure_diagnostics():
    expected = {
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
        '/rosout',
        '/gazebo/model_states',
        '/gazebo/link_states',
        '/amcl_pose',
        '/particle_cloud',
        '/initialpose',
        '/map',
        '/cmd_vel_navigation',
        '/cmd_vel_behaviors',
        '/controller_server/FollowPath/evaluation',
        '/controller_server/FollowPath/trajectory_cloud',
        '/controller_server/FollowPath/transformed_global_plan',
        '/local_costmap/costmap_raw',
        '/local_costmap/published_footprint',
        '/global_costmap/costmap',
        '/global_costmap/costmap_raw',
        '/global_costmap/published_footprint',
    }
    assert expected <= set(RECORD_TOPICS)


def test_replay_rviz_config_uses_create2_demo_rviz(tmp_path):
    assert replay_rviz_config(tmp_path) == (
        tmp_path / 'src/create2_demo/rviz/wandering_mapping.rviz'
    )


def test_replay_robot_description_prefers_captured_calibration(tmp_path):
    run = tmp_path / 'runs/2026-09-01-104908'
    captured = run / 'calibration/robot.urdf.xacro'
    captured.parent.mkdir(parents=True)
    captured.write_text('<robot name="captured"/>')
    workspace = tmp_path / 'workspace'
    fallback = (
        workspace / 'src/create_robot/create_description/urdf'
        / 'rectangular_robot.urdf.xacro'
    )
    fallback.parent.mkdir(parents=True)
    fallback.write_text('<robot name="workspace"/>')

    assert replay_robot_description_xacro(workspace, run) == captured


def test_replay_robot_description_falls_back_to_workspace_xacro(tmp_path):
    run = tmp_path / 'runs/2026-09-01-104908'
    fallback = (
        tmp_path / 'src/create_robot/create_description/urdf'
        / 'rectangular_robot.urdf.xacro'
    )
    fallback.parent.mkdir(parents=True)
    fallback.write_text('<robot name="workspace"/>')

    assert replay_robot_description_xacro(tmp_path, run) == fallback


def test_replay_robot_description_command_uses_xacro_and_sim_time(tmp_path):
    xacro = tmp_path / 'robot with spaces.urdf.xacro'
    command = replay_robot_description_command(xacro)

    assert f'xacro {str(xacro)!r}' in command
    assert 'robot_state_publisher' in command
    assert '-p use_sim_time:=true' in command
    assert 'mktemp --suffix=.urdf' in command
    assert 'robot_description:=' not in command


def test_replay_qos_overrides_make_scan_topics_reliable():
    qos = replay_qos_overrides_text()

    for topic in ('/scan', '/scan_raw', '/scan_clear'):
        assert f'{topic}:' in qos
    assert 'reliability: reliable' in qos
    assert 'durability: volatile' in qos


def test_replay_bag_arguments_do_not_duplicate_recorded_clock(tmp_path):
    bag = tmp_path / 'bag'
    bag.mkdir()
    (bag / 'metadata.yaml').write_text(
        'rosbag2_bagfile_information:\n'
        '  topics_with_message_count:\n'
        '    - topic_metadata:\n'
        '        name: /clock\n'
    )
    qos = tmp_path / 'qos.yaml'

    arguments = replay_bag_arguments(bag, qos)

    assert bag_records_clock(bag)
    assert '--clock' not in arguments
    index = arguments.index('--qos-profile-overrides-path')
    assert arguments[index + 1] == str(qos)


def test_replay_bag_arguments_publish_clock_when_bag_lacks_clock(tmp_path):
    bag = tmp_path / 'bag'
    bag.mkdir()
    (bag / 'metadata.yaml').write_text(
        'rosbag2_bagfile_information:\n'
        '  topics_with_message_count: []\n'
    )
    qos = tmp_path / 'qos.yaml'

    arguments = replay_bag_arguments(bag, qos)

    assert not bag_records_clock(bag)
    assert '--clock' in arguments


def test_navigate_to_pose_ready_command_requires_action_server():
    command = navigate_to_pose_server_ready_command()

    assert 'ros2 action info /navigate_to_pose' in command
    assert 'Action servers: [1-9][0-9]*' in command
    assert 'ros2 action list' not in command
