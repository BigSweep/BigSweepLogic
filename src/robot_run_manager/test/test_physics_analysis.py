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

import math

from robot_run_manager.physics_analysis import (
    build_report,
    calibration_window_summary,
    command_window,
    JointSample,
    PoseSample,
    TwistSample,
    integrate_twists,
    path_distance,
    wheel_summary,
    yaw_change,
)


def test_path_distance_accumulates_segments():
    samples = [
        PoseSample(0, 0.0, 0.0, 0.0),
        PoseSample(1, 3.0, 4.0, 0.0),
        PoseSample(2, 6.0, 8.0, 0.0),
    ]
    assert path_distance(samples) == 10.0


def test_yaw_change_unwraps_across_pi_boundary():
    samples = [
        PoseSample(0, 0.0, 0.0, math.radians(179.0)),
        PoseSample(1, 0.0, 0.0, math.radians(-179.0)),
    ]
    assert math.isclose(yaw_change(samples), math.radians(2.0))


def test_integrate_twists_uses_previous_sample_command():
    samples = [
        TwistSample(0, 0.2, 0.4),
        TwistSample(10_000_000_000, 0.0, 0.0),
    ]
    distance, yaw = integrate_twists(samples)
    assert math.isclose(distance, 2.0)
    assert math.isclose(yaw, 4.0)


def test_command_window_uses_first_motion_to_stop_sample():
    samples = [
        TwistSample(0, 0.0, 0.0),
        TwistSample(1_000_000_000, 0.2, 0.0),
        TwistSample(3_000_000_000, 0.2, 0.0),
        TwistSample(4_000_000_000, 0.0, 0.0),
    ]
    assert command_window(samples) == (1_000_000_000, 4_000_000_000)


def test_calibration_window_reports_travel_sources():
    cmd = [
        TwistSample(0, 0.0, 0.0),
        TwistSample(1_000_000_000, 0.2, 0.0),
        TwistSample(3_000_000_000, 0.2, 0.0),
        TwistSample(4_000_000_000, 0.0, 0.0),
    ]
    odom = [
        PoseSample(1_000_000_000, 0.0, 0.0, 0.0),
        PoseSample(4_000_000_000, 2.0, 0.0, 0.0),
    ]
    truth = [
        PoseSample(1_000_000_000, 0.0, 0.0, 0.0),
        PoseSample(4_000_000_000, 1.95, 0.0, 0.0),
    ]
    amcl = [
        PoseSample(1_000_000_000, 0.0, 0.0, 0.0),
        PoseSample(4_000_000_000, 1.9, 0.0, 0.0),
    ]
    joints = [
        JointSample(1_000_000_000, {'left_rear_wheel_joint': 2.0}),
        JointSample(4_000_000_000, {'left_rear_wheel_joint': 2.0}),
    ]
    summary = calibration_window_summary(
        cmd,
        truth,
        odom,
        amcl,
        joints,
        wheel_radius=0.12,
        expected_distance=2.0,
        expected_yaw=None,
    )
    assert math.isclose(summary['commanded_time_required_s'], 3.0)
    assert math.isclose(summary['distance_m']['odom'], 2.0)
    assert math.isclose(summary['distance_m']['gazebo'], 1.95)
    assert math.isclose(summary['distance_m']['amcl_map'], 1.9)
    assert math.isclose(
        summary['wheels']['integrated_wheel_travel_m']
        ['left_rear_wheel_joint'],
        0.72,
    )


def test_wheel_summary_integrates_named_wheel_velocity():
    samples = [
        JointSample(0, {'left_rear_wheel_joint': 1.0}),
        JointSample(2_000_000_000, {'left_rear_wheel_joint': 3.0}),
    ]
    summary = wheel_summary(samples, wheel_radius=0.12)
    assert summary['names'] == ['left_rear_wheel_joint']
    assert math.isclose(
        summary['integrated_wheel_travel_m']['left_rear_wheel_joint'],
        0.24,
    )


def test_build_report_keeps_expected_yaw_errors(monkeypatch, tmp_path):
    bag = tmp_path / 'bag'
    bag.mkdir()
    (bag / 'metadata.yaml').write_text('', encoding='utf-8')

    def fake_read_bag(path, model_name):
        return (
            {},
            [
                PoseSample(0, 0.0, 0.0, 0.0),
                PoseSample(500_000_000, 0.0, 0.0, 2.0),
                PoseSample(1_000_000_000, 0.0, 0.0, 3.9),
            ],
            [
                PoseSample(0, 0.0, 0.0, 0.0),
                PoseSample(500_000_000, 0.0, 0.0, 2.1),
                PoseSample(1_000_000_000, 0.0, 0.0, 4.1),
            ],
            [],
            [
                TwistSample(0, 0.0, 4.0),
                TwistSample(1_000_000_000, 0.0, 0.0),
            ],
            [],
            [],
            {},
        )

    monkeypatch.setattr(
        'robot_run_manager.physics_analysis.read_bag',
        fake_read_bag,
    )
    report = build_report(
        bag,
        'robot',
        0.12,
        expected_distance=0.0,
        expected_yaw=4.0,
    )
    assert math.isclose(
        report['expected_errors']['cmd_distance_minus_expected'],
        0.0,
    )
    assert math.isclose(
        report['expected_errors']['gazebo_yaw_minus_expected'],
        -0.1,
    )
    assert math.isclose(
        report['expected_errors']['odom_yaw_minus_expected'],
        0.1,
    )
