"""No ROS graph, Gazebo or hardware: call the actual control-path methods."""
import importlib.util
import math
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from geometry_msgs.msg import Twist
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from std_srvs.srv import Trigger


def load(name):
    path = Path(__file__).parents[1] / 'scripts' / (name + '.py')
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


TRACER = load('clockwise_wall_tracer')
COORD = load('exploration_coordinator')


def scan(stamp=9.9, value=4.0):
    message = LaserScan(angle_min=-math.pi, angle_increment=math.pi / 180,
                        range_min=0.05, range_max=12.0, ranges=[float(value)] * 361)
    message.header.frame_id = 'laser_frame'
    message.header.stamp = Time(seconds=stamp).to_msg()
    return message


def tracer():
    obj = SimpleNamespace(
        _scan=None, _scan_stamp=None, _scan_received=None, _scan_start_time=None,
        _scan_error='waiting for a scan', _alignment_safety_abort=False,
        _alignment_pending=False, _alignment_goal_handle=None,
        _alignment_complete=True, _outside_corner_start_yaw=1.0,
        _outside_corner_started_at=Time(seconds=1), _backup_start=(0, 0),
        _sensor_fault_pub=Mock(), _cmd=Mock(), _active=Mock(), _set_state=Mock(),
        get_parameter=lambda key: SimpleNamespace(value=0.3),
        get_clock=lambda: SimpleNamespace(now=lambda: Time(seconds=10)),
    )
    for name in ('_scan_callback', '_control'):
        setattr(obj, name, getattr(TRACER.ClockwiseWallTracer, name).__get__(obj))
    return obj


def coordinator():
    obj = SimpleNamespace(
        _sensor_seen=None, _sensor_fault=True, _sensor_ever_healthy=False,
        _sensor_stop_latched=False, _commands={'wall': Twist(), 'nav': Twist(), 'recovery': Twist()},
        _command_times={'wall': None, 'nav': None, 'recovery': None},
        _output=Mock(), _state_output=Mock(), _state=COORD.State.FRONTIER_NAVIGATION,
        _wall_state='search', get_clock=lambda: SimpleNamespace(now=lambda: Time(seconds=10)),
        get_parameter=lambda name: SimpleNamespace(value=0.35),
    )
    for name in ('_sensor_health', '_discard_commands', '_sensor_blocked', '_reset_sensor_stop',
                 '_evaluate', '_fresh', '_command'):
        setattr(obj, name, getattr(COORD.ExplorationCoordinator, name).__get__(obj))
    return obj


@pytest.mark.parametrize('stamp,value', [(8.0, 4.0), (10.1, 4.0), (0.0, 4.0),
                                        (9.9, math.nan), (9.9, math.inf)])
def test_invalid_scan_does_not_replace_accepted_geometry(stamp, value):
    obj = tracer()
    obj._scan_callback(scan(stamp, value))
    assert obj._scan is None
    assert obj._scan_error is not None


def test_fresh_scan_is_accepted_and_repeated_scan_rejected(monkeypatch):
    monkeypatch.setattr(TRACER.time, 'monotonic', lambda: 100.0)
    obj = tracer()
    message = scan()
    obj._scan_callback(message)
    assert obj._scan is message
    assert obj._scan_error is None
    obj._scan_callback(message)
    assert obj._scan_error is not None


@pytest.mark.parametrize('receipt', [None, 99.0, 101.0])
def test_stale_scan_stops_and_cancels_alignment_with_ros_clock_frozen(receipt, monkeypatch):
    monkeypatch.setattr(TRACER.time, 'monotonic', lambda: 100.0)
    obj = tracer()
    obj._scan_received = receipt
    obj._scan_stamp = Time(seconds=9.9).nanoseconds
    obj._scan_error = None
    obj._alignment_goal_handle = Mock()
    obj._control()
    assert obj._sensor_fault_pub.publish.call_args.args[0].data is True
    assert obj._cmd.publish.call_args.args[0].linear.x == 0.0
    assert obj._alignment_safety_abort
    assert not obj._alignment_complete
    obj._alignment_goal_handle.cancel_goal_async.assert_called_once()


def test_fault_blocks_nav_and_recovery_until_explicit_reset(monkeypatch):
    monkeypatch.setattr(COORD.time, 'monotonic', lambda: 100.0)
    obj = coordinator()
    obj._sensor_health(Bool(data=False))
    obj._command_times['nav'] = 100.0
    obj._commands['nav'].linear.x = 0.3
    obj._sensor_health(Bool(data=True))
    obj._evaluate()
    assert obj._output.publish.call_args.args[0].linear.x == 0.0
    assert obj._state_output.publish.call_args.args[0].data == 'SENSOR_STOP'
    obj._sensor_health(Bool(data=False))
    assert obj._sensor_blocked()  # Data restoration alone cannot replay motion.
    obj._state = COORD.State.RECOVERY
    moving = Twist()
    moving.linear.x = -0.2
    obj._command('recovery', moving)
    assert obj._command_times['recovery'] is None
    response = obj._reset_sensor_stop(Trigger.Request(), Trigger.Response())
    assert response.success
    assert not obj._sensor_blocked()
    assert all(stamp is None for stamp in obj._command_times.values())


def test_missing_health_heartbeat_latches_stop(monkeypatch):
    obj = coordinator()
    monkeypatch.setattr(COORD.time, 'monotonic', lambda: 100.0)
    obj._sensor_health(Bool(data=False))
    monkeypatch.setattr(COORD.time, 'monotonic', lambda: 101.0)
    obj._evaluate()
    assert obj._sensor_stop_latched
    assert not obj._reset_sensor_stop(Trigger.Request(), Trigger.Response()).success


def test_initial_sensor_wait_does_not_require_reset_after_first_good_scan(monkeypatch):
    monkeypatch.setattr(COORD.time, 'monotonic', lambda: 100.0)
    obj = coordinator()
    obj._sensor_health(Bool(data=True))
    assert obj._sensor_blocked()
    obj._sensor_health(Bool(data=False))
    assert not obj._sensor_blocked()


def test_coordinator_receipt_timeout_ignores_frozen_ros_time(monkeypatch):
    obj = coordinator()
    obj._command_times['nav'] = 100.0
    monkeypatch.setattr(COORD.time, 'monotonic', lambda: 100.1)
    assert obj._fresh('nav')
    monkeypatch.setattr(COORD.time, 'monotonic', lambda: 101.0)
    assert not obj._fresh('nav')


def test_late_alignment_success_cannot_clear_sensor_fault_reacquisition():
    obj = tracer()
    obj._alignment_sensor_abort = True
    obj._alignment_safety_abort = True
    obj._alignment_pending = True
    obj._alignment_goal_handle = Mock()
    obj._alignment_complete = True
    obj._alignment_goal_result = TRACER.ClockwiseWallTracer._alignment_goal_result.__get__(obj)
    future = Mock()
    future.result.return_value = SimpleNamespace(status=4)
    obj._alignment_goal_result(future)
    assert not obj._alignment_complete
    assert not obj._alignment_pending
    assert obj._alignment_goal_handle is None
    obj._set_state.assert_called_with('sensor_fault_requires_wall_reacquisition')
