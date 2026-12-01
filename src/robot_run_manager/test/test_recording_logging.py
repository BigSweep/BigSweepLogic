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

"""Verify recording evidence and mixed-QoS log reception on an isolated ROS domain."""
import json
import math
import time

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rcl_interfaces.msg import Log
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from sensor_msgs.msg import LaserScan
import yaml

from robot_run_manager.recording_logging import (
    RecordingObserver, RGBD_TOPICS, recording_topics, scan_counts, write_qos,
)


def test_scan_counts_distinguish_range_limits_from_missing_returns():
    scan = LaserScan(range_min=0.15, range_max=12.0,
                     ranges=[1.0, float('inf'), float('nan'), -float('inf'), .1, 13.0])
    assert scan_counts(scan) == dict(slots=6, valid=1, no_return=1, nan=1,
                                     below_min=1, above_max=1, negative_inf=1)


def test_lightweight_retains_motion_evidence_and_full_profile_is_available(tmp_path):
    topics = ['/scan', '/odom', '/tf', '/rosout', '/camera/d455/imu',
              '/camera/d455/depth/color/points', '/camera/d455/color/image_raw',
              '/local_costmap/costmap_raw', '/trajectories']
    assert recording_topics(topics) == topics[:5]
    assert '/trajectories' in recording_topics(topics, False)
    assert '/camera/d455/depth/color/points' not in recording_topics(topics, False)
    assert set(RGBD_TOPICS) <= set(recording_topics(topics, rgbd=True))
    assert '/camera/d455/depth/color/points' not in recording_topics(topics, rgbd=True)
    qos = yaml.safe_load(write_qos(tmp_path).read_text())
    assert qos['/rosout']['reliability'] == 'best_effort'
    assert qos['/rosout']['durability'] == 'volatile'
    assert qos['/recording/hardware_inventory']['durability'] == 'transient_local'
    assert qos['/recording/hardware']['depth'] == 10


def test_observer_receives_mixed_qos_and_preserves_diagnostic_reasons(tmp_path):
    rclpy.init(args=[])
    observer = RecordingObserver(tmp_path)
    publisher_node = rclpy.create_node('synthetic_logging_test')
    try:
        reliable = publisher_node.create_publisher(Log, '/rosout', 10)
        best_effort = publisher_node.create_publisher(
            Log, '/rosout', QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            reliable.publish(Log(level=30, name='test_reliable', msg='queue full'))
            best_effort.publish(Log(level=40, name='test_best_effort', msg='old timestamp'))
            rclpy.spin_once(observer, timeout_sec=.05)
            text = (tmp_path / 'rosout.jsonl').read_text()
            if 'test_reliable' in text and 'test_best_effort' in text:
                break
        assert 'queue full' in text and 'old timestamp' in text
        diagnostic = DiagnosticArray(status=[DiagnosticStatus(
            level=b'\x01', name='camera', message='Frequency too low',
            values=[KeyValue(key='Actual frequency', value='12.3')])])
        observer.on_diagnostics(diagnostic)
        scan = LaserScan(range_min=.15, range_max=12., ranges=[1., math.inf])
        scan.header.stamp.sec = 100
        observer.on_scan(scan)
        scan.header.stamp.sec = 101
        observer.on_scan(scan)
        observer.health()
        observer.graph()
        observer.resources()
        records = [json.loads(line) for line in (tmp_path / 'health.jsonl').read_text().splitlines()]
        assert any(r.get('event') == 'scan_gap_or_clock_jump' for r in records)
        assert records[-1]['scan_window']['no_return'] == 2
        assert '12.3' in (tmp_path / 'diagnostics.jsonl').read_text()
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline and observer.hardware.latest is None:
            time.sleep(.02)
        observer.resources()
        assert 'run_filesystem_free_bytes' in (tmp_path / 'resources.jsonl').read_text()
        assert (tmp_path / 'hardware_inventory.json').is_file()
        assert '/rosout' in (tmp_path / 'publishers.jsonl').read_text()
    finally:
        observer.close_logs()
        publisher_node.destroy_node()
        observer.destroy_node()
        rclpy.try_shutdown()
    assert 'observer_stopped' in (tmp_path / 'health.jsonl').read_text()


def test_manager_records_profile_and_console_evidence(tmp_path):
    from types import SimpleNamespace
    from robot_run_manager.main import RunManagerWindow
    calls = []
    text = SimpleNamespace(text=lambda: 'test')
    window = SimpleNamespace(
        preflight_passed=True, runs_dir=tmp_path, workspace=tmp_path,
        _is_running=lambda name: False,
        _capture_calibration=lambda path: [],
        lightweight_recording=SimpleNamespace(isChecked=lambda: True),
        rgbd_capture=SimpleNamespace(isChecked=lambda: False),
        d455_navigation=SimpleNamespace(isChecked=lambda: True),
        role_selector=SimpleNamespace(currentText=lambda: 'Development / simulation'),
        processes={},
        operator_input=text, scenario_input=text,
        _git_revision=lambda: None, _utc_now=RunManagerWindow._utc_now,
        _write_metadata=lambda: None,
        run_label=SimpleNamespace(setText=lambda text: None),
        _start_process=lambda *args: calls.append(args),
        output=SimpleNamespace(appendPlainText=lambda text: None),
    )
    RunManagerWindow.start_recording(window)
    assert window.run_metadata['recording_profile'] == 'lightweight'
    assert '/scan' in window.run_metadata['topics_requested']
    assert '/recording/hardware' in window.run_metadata['topics_requested']
    assert '/recording/hardware_inventory' in window.run_metadata['topics_requested']
    assert '/camera/d455/color/image_raw' not in window.run_metadata['topics_requested']
    recording = next(args for args in calls if args[0] == 'recording')
    assert '--qos-profile-overrides-path' in recording[2]
    assert any(args[0].startswith('recording_observer_') for args in calls)
    RunManagerWindow._save_run_console(window, 'rviz', 'Message filter queue full\n')
    log = json.loads((window.active_run / 'logs' / 'console.jsonl').read_text())
    assert log['process'] == 'rviz' and 'queue full' in log['text']
    window._request_stop = lambda name: calls.append(('stop', name))
    window.close_pending = False
    RunManagerWindow._finalize_recording(window, 0)
    assert window.active_run is None
    assert any(args[0] == 'stop' for args in calls)


def test_camera_modes_enable_color_only_for_optional_reconstruction():
    from types import SimpleNamespace
    from robot_run_manager.main import RunManagerWindow
    for nav, capture in [(False, False), (True, False), (False, True), (True, True)]:
        window = SimpleNamespace(
            d455_navigation=SimpleNamespace(isChecked=lambda: nav),
            rgbd_capture=SimpleNamespace(isChecked=lambda: capture))
        arguments = RunManagerWindow._camera_launch_arguments(window)
        assert f'use_d455:={str(nav or capture).lower()}' in arguments
        assert f'use_d455_navigation:={str(nav).lower()}' in arguments
        assert f'use_d455_rgbd:={str(capture).lower()}' in arguments


def test_rgbd_recording_refuses_missing_image_publishers(tmp_path):
    from types import SimpleNamespace
    from robot_run_manager.main import RunManagerWindow
    messages = []
    window = SimpleNamespace(
        preflight_passed=True, _is_running=lambda name: False,
        rgbd_capture=SimpleNamespace(isChecked=lambda: True),
        ros_node=SimpleNamespace(get_publishers_info_by_topic=lambda topic: []),
        output=SimpleNamespace(appendPlainText=messages.append))
    RunManagerWindow.start_recording(window)
    assert 'RGB-D capture cannot start' in messages[0]
