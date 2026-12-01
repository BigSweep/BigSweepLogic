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
