# Copyright 2026 jjhollad
# SPDX-License-Identifier: Apache-2.0
"""Level display must preserve angle signs and hide untrustworthy measurements."""
import math
import pytest
from robot_run_manager.camera_level import LevelEstimate


def feed(model, acceleration=(0., -9.81, 0.), gyro=(0., 0., 0.), start=0.):
    for i in range(101):
        t = start + i * .01
        model.add(acceleration, gyro, 100 + t, 100 + t + .01, 200 + t,
                  'd455_imu_optical_frame')
    return model.snapshot(201 + start)


def test_level_and_signed_forward_backward():
    model = LevelEstimate()
    assert feed(model)['total_deg'] == pytest.approx(0.)
    for degrees in (-10., 10.):
        angle = math.radians(degrees)
        reading = feed(LevelEstimate(), (0., -9.81 * math.cos(angle), -9.81 * math.sin(angle)))
        assert reading['forward_deg'] == pytest.approx(degrees)
        assert reading['total_deg'] == pytest.approx(abs(degrees))
        assert reading['side_deg'] == pytest.approx(0.)


def test_side_angle_does_not_cancel_forward_angle():
    reading = feed(LevelEstimate(), (.1, -9.8, -.1))
    assert reading['side_deg'] > 0 and reading['forward_deg'] > 0
    assert reading['total_deg'] > reading['side_deg']


def test_stale_receipt_clears_display_and_needs_new_average():
    model = LevelEstimate()
    assert feed(model)['valid']
    assert not model.snapshot(202.)['valid']
    model.add((0., -9.81, 0.), (0., 0., 0.), 102., 102., 202., 'd455_imu_optical_frame')
    assert not model.snapshot(202.)['valid']


@pytest.mark.parametrize('acceleration,gyro,stamp,ros_now,frame', [
    ((float('nan'), -9., 0.), (0., 0., 0.), 102., 102., 'd455_imu_optical_frame'),
    ((0., -9., 0.), (0., 0., 0.), 102., 103., 'd455_imu_optical_frame'),
    ((0., -9., 0.), (0., 0., 0.), 104., 103., 'd455_imu_optical_frame'),
    ((0., -9., 0.), (0., 0., .1), 102., 102., 'd455_imu_optical_frame'),
    ((0., 0., 0.), (0., 0., 0.), 102., 102., 'd455_imu_optical_frame'),
    ((0., -9., 0.), (0., 0., 0.), 102., 102., 'base_link'),
])
def test_bad_data_never_leaves_a_good_angle_on_display(acceleration, gyro, stamp, ros_now, frame):
    model = LevelEstimate()
    assert feed(model)['valid']
    model.add(acceleration, gyro, stamp, ros_now, 201.1, frame)
    assert not model.snapshot(201.1)['valid']


def test_clock_reset_reacquires_without_reusing_previous_samples():
    model = LevelEstimate()
    assert feed(model)['valid']
    model.add((0., -9.81, 0.), (0., 0., 0.), 100., 100., 201.01, 'd455_imu_optical_frame')
    assert not model.snapshot(201.01)['valid']
    for i in range(50):
        t = i * .01
        model.add((0., -9.81, 0.), (0., 0., 0.), 100.01+t, 100.01+t, 201.02+t,
                  'd455_imu_optical_frame')
    assert model.snapshot(201.51)['valid']


def test_inverted_camera_cannot_report_level():
    assert not feed(LevelEstimate(), (0., 9.81, 0.))['valid']


def test_varying_acceleration_requests_stationarity():
    model = LevelEstimate()
    for i in range(100):
        t = i * .01
        model.add(((-1.)**i, -9.8, 0.), (0., 0., 0.), 100+t, 100+t, 200+t,
                  'd455_imu_optical_frame')
    assert not model.snapshot(201.)['valid']


def test_widget_hides_numbers_and_bubble_after_stream_stops():
    import time
    from types import SimpleNamespace
    from PyQt5.QtWidgets import QApplication
    from robot_run_manager.camera_level_widget import CameraLevelWidget
    app = QApplication.instance() or QApplication([])
    node = SimpleNamespace(create_subscription=lambda *args: object())
    widget = CameraLevelWidget(node)
    now = time.monotonic()
    for i in range(100):
        t = i * .01
        widget.estimate.add((0., -9.81, -.1), (0., 0., 0.),
                            100+t, 100+t, now-1+t, 'd455_imu_optical_frame')
    widget.refresh()
    assert widget.total.text() != '—'
    assert widget.bubble.reading is not None
    widget.estimate.last_receipt = now - 2
    widget.refresh()
    assert widget.total.text() == widget.forward.text() == widget.side.text() == '—'
    assert widget.bubble.reading is None
    widget.timer.stop()
    widget.close()
    app.processEvents()


@pytest.fixture
def level_manager(monkeypatch, tmp_path):
    """Exercise the wired Qt tab without a ROS graph, hardware or desktop settings."""
    from unittest.mock import Mock
    from PyQt5.QtCore import QSettings
    from PyQt5.QtWidgets import QApplication, QWidget
    from robot_run_manager import main

    app = QApplication.instance() or QApplication([])
    settings = QSettings(str(tmp_path / 'settings.ini'), QSettings.IniFormat)
    monkeypatch.setattr(main, 'QSettings', Mock(return_value=settings, NoError=QSettings.NoError))
    monkeypatch.setattr(main, 'SupervisorTree', Mock())
    monkeypatch.setattr(main.RunManagerWindow, '_build_behavior_tree_tab', lambda self: QWidget())
    monkeypatch.setattr(main.RunManagerWindow, '_tick_behavior_tree', lambda self: None)
    monkeypatch.setattr(main.RunManagerWindow, '_spin_ros_once', lambda self: None)
    monkeypatch.setattr(main.RunManagerWindow, '_start_process', Mock())
    monkeypatch.setattr(main.RunManagerWindow, '_request_stop', Mock())
    monkeypatch.setattr(main, 'camera_in_use', Mock(return_value=None))
    window = main.RunManagerWindow(Mock())
    yield window
    window.close()
    app.processEvents()


def test_real_camera_tab_starts_only_d455_and_releases_it_on_leave(level_manager):
    from unittest.mock import Mock
    from PyQt5.QtCore import QProcess

    window = level_manager
    tabs = window.centralWidget()
    window.role_selector.setCurrentText('Real robot')
    tabs.setCurrentWidget(window.camera_level_widget)
    assert window.level_timer.isActive()
    tabs.setCurrentIndex(0)
    assert not window.level_timer.isActive()
    window._start_process.assert_not_called()

    tabs.setCurrentWidget(window.camera_level_widget)
    window.level_timer.timeout.emit()
    window._start_process.assert_called_once()
    name, program, args = window._start_process.call_args.args
    assert (name, program) == ('level_camera', 'ros2')
    assert args[:3] == ['launch', 'generic_motor_driver', 'realsense_d455.launch.py']
    assert 'enable_imu:=true' in args and 'enable_rgbd:=false' in args
    camera = Mock()
    camera.state.return_value = QProcess.Running
    window.processes[name] = camera
    window.level_start.click()
    window._start_process.assert_called_once()
    tabs.setCurrentIndex(0)
    window._request_stop.assert_called_once_with('level_camera')
    camera.state.return_value = QProcess.NotRunning


@pytest.mark.parametrize('publisher', [True, False])
def test_existing_publisher_or_starting_driver_is_observed_only(level_manager, monkeypatch, publisher):
    from robot_run_manager import main
    from robot_run_manager.camera_level import camera_in_use

    window = level_manager
    monkeypatch.setattr(main, 'camera_in_use', camera_in_use)
    window.ros_node.get_publishers_info_by_topic.return_value = [object()] if publisher else []
    window.ros_node.get_node_names_and_namespaces.return_value = [('d455', '/camera')]
    window.role_selector.setCurrentText('Real robot')
    window.centralWidget().setCurrentWidget(window.camera_level_widget)
    window.level_timer.timeout.emit()
    window.ros_node.get_publishers_info_by_topic.assert_called_with('/camera/d455/imu')
    window.centralWidget().setCurrentIndex(0)
    window._start_process.assert_not_called()
    window._request_stop.assert_not_called()


def test_camera_only_button_and_simulation_mode(level_manager):
    window = level_manager
    tabs = window.centralWidget()
    tabs.setCurrentWidget(window.camera_level_widget)
    assert not window.level_timer.isActive()
    window.level_start.click()
    window._start_process.assert_called_once()
    window._start_process.reset_mock()
    tabs.setCurrentIndex(0)
    window.role_selector.setCurrentText('Development / simulation')
    tabs.setCurrentWidget(window.camera_level_widget)
    assert not window.level_timer.isActive()
    assert not window.level_start.isEnabled()
    window.level_start.click()
    window._start_process.assert_not_called()


def test_camera_tab_does_not_compete_with_pending_launch(level_manager):
    window = level_manager
    window.role_selector.setCurrentText('Real robot')
    window.lidar_pending['mapping'] = object()
    window.centralWidget().setCurrentWidget(window.camera_level_widget)
    window.level_timer.timeout.emit()
    window._start_process.assert_not_called()
    assert 'active run' in window.camera_level_widget.source_status.text()
