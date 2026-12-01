"""Check reproducible runtime capture and explicit partial failure reporting."""
import subprocess
from types import SimpleNamespace

from robot_run_manager.recording_snapshot import capture


def test_capture_keeps_node_names_and_reports_unavailable_parameters(tmp_path, monkeypatch):
    def run(arguments, **kwargs):
        if arguments[1:3] == ['topic', 'list']:
            return SimpleNamespace(stdout='/wheel/odometry [nav_msgs/msg/Odometry]\n')
        if arguments[1:3] == ['node', 'list']:
            return SimpleNamespace(stdout='/motor_driver\n/namespace/controller\n')
        if arguments[-1] == '/motor_driver':
            return SimpleNamespace(stdout='/motor_driver:\n  ros__parameters:\n    wheel_base: 0.57\n')
        raise subprocess.TimeoutExpired(arguments, 5)
    monkeypatch.setattr(subprocess, 'run', run)
    manifest = capture(tmp_path)
    motor_file = manifest['nodes']['/motor_driver']['file']
    assert 'wheel_base: 0.57' in (tmp_path / motor_file).read_text()
    assert 'error' in manifest['nodes']['/namespace/controller']
    assert '/wheel/odometry' in (tmp_path / 'topics.txt').read_text()
    assert (tmp_path / 'manifest.json').is_file()


def test_capture_reports_missing_ros_cli(tmp_path, monkeypatch):
    def unavailable(*args, **kwargs):
        raise FileNotFoundError('ros2')
    monkeypatch.setattr(subprocess, 'run', unavailable)
    manifest = capture(tmp_path)
    assert len(manifest['errors']) == 2
    assert manifest['nodes'] == {}
