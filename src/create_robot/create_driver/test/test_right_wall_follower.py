import importlib.util
from pathlib import Path

import pytest

import math
from types import SimpleNamespace
from unittest.mock import Mock

from geometry_msgs.msg import Twist
from rclpy.time import Time
from sensor_msgs.msg import LaserScan


SCRIPT = Path(__file__).parents[1] / 'scripts' / 'opencv_hallway_mapping_driver.py'
SPEC = importlib.util.spec_from_file_location('right_wall_follower', SCRIPT)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)
Driver = MODULE.OpenCvHallwayMappingDriver


@pytest.mark.parametrize(
    'clearance, expected_sign',
    [
        (1.30, -1),  # Too far from right wall: turn right.
        (0.70, 1),   # Too close to right wall: turn left.
        (1.00, 0),
    ],
)
def test_wall_distance_steering_direction(clearance, expected_sign):
    angular = Driver.wall_steering(clearance, 1.0, 0.0, 0.85, 1.25, 0.45)
    if expected_sign == 0:
        assert angular == pytest.approx(0.0)
    else:
        assert angular * expected_sign > 0.0


def test_wall_steering_is_limited():
    assert Driver.wall_steering(3.0, 1.0, 0.0, 2.0, 1.25, 0.45) == -0.45
    assert Driver.wall_steering(0.1, 1.0, 0.0, 2.0, 1.25, 0.45) == 0.45


def test_wall_heading_correction_is_preserved():
    angular = Driver.wall_steering(1.0, 1.0, 0.1, 0.85, 1.25, 0.45)
    assert angular == pytest.approx(0.125)


def test_parallel_wall_clearance_uses_right_body_edge():
    assert Driver.wall_body_clearance((0.0, -1.45, 0.0)) == pytest.approx(1.0)


def test_angled_wall_uses_nearest_body_corner():
    parallel = Driver.wall_body_clearance((0.0, -1.45, 0.0))
    angled = Driver.wall_body_clearance((0.0, -1.45, 0.35))
    assert angled < parallel


def test_front_clearance_subtracts_front_footprint_projection():
    assert Driver.body_clearance_for_rays([1.0], [0.0]) == pytest.approx(-0.05)


# Exercise the real callback/decision methods without creating a ROS context.


def follower():
    obj = SimpleNamespace(
        enabled=True, command_timeout=0.3, max_scan_age=0.3,
        future_stamp_tolerance=0.02, scan_frame='laser_frame',
        min_front_valid_fraction=0.5, front_arc=math.radians(26),
        command_filter_alpha=0.35, last_cmd=Twist(),
        filtered_right_y=1.0, filtered_heading=0.0, wall_lost_since=None,
        last_scan_received=None, last_scan_stamp=None, last_debug_time=Time(seconds=10),
        debug_log_period=1.0, state='FOLLOW_RIGHT_WALL',
        emergency_body_clearance=0.15, stop_distance=0.45,
        min_forward_distance=0.25, lookahead_distance=1.2, side_range=2.2,
        min_wall_points=5, search_forward_when_uncertain=True,
        wall_lost_timeout=10.0, crawl_speed=0.12, search_angular_speed=0.18,
        turn_left_speed=0.30, linear_speed=0.25, slow_distance=0.85,
        filter_alpha=0.3, center_gain=0.85, heading_gain=1.25, max_angular_speed=0.45,
        cmd_pub=Mock(), publish_status=Mock(),
        get_clock=lambda: SimpleNamespace(now=lambda: Time(seconds=10)),
    )
    for name in ('scan_callback', 'watchdog_callback', 'stop_motion',
                 'reset_control_history', 'scan_timing_error', 'compute_command',
                 'smooth_command', 'scan_to_points', 'front_clearance',
                 'minimum_body_clearance', 'fit_wall_line', 'scan_observation_error'):
        setattr(obj, name, getattr(Driver, name).__get__(obj))
    obj.body_clearance_for_rays = Driver.body_clearance_for_rays
    obj.wall_body_clearance = Driver.wall_body_clearance
    obj.wall_steering = Driver.wall_steering
    return obj


def scan(value=4.0, stamp=9.9):
    result = LaserScan(angle_min=-math.pi, angle_max=math.pi,
                       angle_increment=math.pi / 180, range_min=0.05,
                       range_max=12.0, ranges=[float(value)] * 361)
    result.header.frame_id = 'laser_frame'
    result.header.stamp = Time(seconds=stamp).to_msg()
    return result


def assert_stopped(node):
    command = node.cmd_pub.publish.call_args.args[0]
    assert command.linear.x == 0.0
    assert command.angular.z == 0.0
    assert node.last_cmd.linear.x == 0.0
    assert node.filtered_right_y is None


@pytest.mark.parametrize('value', [math.nan, math.inf, -math.inf, 0.0, 20.0])
def test_invalid_observations_stop_without_search(value):
    node = follower()
    target, _ = node.compute_command(scan(value))
    assert target.linear.x == target.angular.z == 0.0
    assert node.state == 'INVALID_SCAN'


def test_missing_front_sector_does_not_mean_clear():
    message = scan()
    message.ranges = list(message.ranges[:150]) + [math.nan] * 61 + list(message.ranges[211:])
    node = follower()
    target, _ = node.compute_command(message)
    assert target.linear.x == target.angular.z == 0.0
    assert node.state == 'INVALID_SCAN'


def test_observed_clear_scan_preserves_search_behavior():
    node = follower()
    target, _ = node.compute_command(scan())
    assert node.state == 'SEARCH_RIGHT'
    assert target.linear.x > 0.0


@pytest.mark.parametrize('state,target_w', [
    ('EMERGENCY_CLEARANCE_STOP', 0.0), ('INVALID_SCAN', 0.0),
    ('WALL_LOST', 0.0), ('TURN_LEFT', 0.3),
])
def test_protective_decisions_bypass_smoothing(state, target_w):
    node = follower()
    node.state = state
    node.last_cmd.linear.x = 0.25
    node.last_cmd.angular.z = -0.2
    result = Twist()
    result.angular.z = target_w
    result = node.smooth_command(result)
    assert result.linear.x == 0.0
    assert result.angular.z == target_w


@pytest.mark.parametrize('stamp', [0.0, 8.0, 10.1])
def test_old_zero_or_future_scan_stops_immediately(stamp):
    node = follower()
    node.last_cmd.linear.x = 0.25
    node.scan_callback(scan(stamp=stamp))
    assert_stopped(node)
    assert node.state == 'STALE_SCAN'


def test_duplicate_timestamp_does_not_refresh_receipt(monkeypatch):
    node = follower()
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.0)
    node.scan_callback(scan())
    received = node.last_scan_received
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.2)
    node.scan_callback(scan())
    assert_stopped(node)
    assert node.last_scan_received == received


@pytest.mark.parametrize('receipt', [None, 99.0, 101.0])
def test_watchdog_stops_with_frozen_ros_clock_and_resets_history(receipt, monkeypatch):
    node = follower()
    node.last_scan_received = receipt
    node.last_scan_stamp = Time(seconds=9.9).nanoseconds
    node.last_cmd.linear.x = 0.25
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.0)
    node.watchdog_callback()
    assert_stopped(node)


def test_fresh_scan_does_not_trigger_watchdog(monkeypatch):
    node = follower()
    node.last_scan_received = 99.9
    node.last_scan_stamp = Time(seconds=9.9).nanoseconds
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.0)
    node.watchdog_callback()
    node.cmd_pub.publish.assert_not_called()
