"""GUI stop and bag replay must not bypass the physical drive authority."""
from types import SimpleNamespace
from robot_run_manager.main import RunManagerWindow, replay_bag_arguments, RECORD_TOPICS


def test_real_robot_stop_uses_latched_request_not_competing_cmd_vel():
    requests, legacy = [], []
    window = SimpleNamespace(
        _send_drive_stop=requests.append,
        cmd_vel_publisher=SimpleNamespace(publish=legacy.append),
        _is_real_robot_role=lambda: True,
        stop_publish_count=0,
        stop_timer=SimpleNamespace(stop=lambda: None))
    RunManagerWindow._publish_stop(window)
    assert requests==[True]
    assert not legacy


def test_reset_is_distinct_from_arm_and_clears_only_the_gui_stop_source():
    requests, calls = [], []
    window = SimpleNamespace(
        _send_drive_stop=requests.append,
        stop_timer=SimpleNamespace(stop=lambda: None),
        drive_stop_asserted=False,
        _drive_call=lambda kind, name, request: calls.append(name))
    RunManagerWindow._reset_drive_stop(window)
    assert requests[0] is False
    assert calls==['/drive_authority/reset']


def test_replay_control_traffic_is_remapped_to_inert_names(tmp_path):
    arguments=replay_bag_arguments(tmp_path/'bag',tmp_path/'qos.yaml')
    for topic in ['/drive/cmd_vel','/cmd_vel_joy','/cmd_vel_calibration',
                  '/cmd_vel_navigation','/drive/emergency_stop','/relay_command']:
        assert topic+':=/replay'+topic in arguments
    assert {'/drive/cmd_vel','/drive/status','/drive_authority/status',
            '/drive/emergency_stop'} <= set(RECORD_TOPICS)


def test_gui_stop_cannot_be_released_before_authority_acknowledgement():
    messages=[]
    window=SimpleNamespace(drive_stop_asserted=True,drive_stop_source='gui-test',
        drive_state={'stop_sources':[]},output=SimpleNamespace(appendPlainText=messages.append))
    RunManagerWindow._reset_drive_stop(window)
    assert messages and 'acknowledge' in messages[0]


def test_gui_arm_preserves_preflight_requirement(monkeypatch):
    import robot_run_manager.main as module
    calls=[]
    monkeypatch.setattr(module.QMessageBox,'warning',lambda *args: calls.append('warning'))
    window=SimpleNamespace(_is_real_robot_role=lambda:True,preflight_passed=False)
    RunManagerWindow._enable_drive(window,True)
    assert calls==['warning']
