"""Command selection regressions; no processes or hardware are started here."""
import importlib.util
from pathlib import Path

from geometry_msgs.msg import Twist
import pytest

SPEC = importlib.util.spec_from_file_location(
    'drive_command_authority', Path(__file__).parents[1] / 'scripts/drive_command_authority.py')
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)
State = MODULE.AuthorityState


def command(x=.1, yaw=0.):
    msg = Twist()
    msg.linear.x, msg.angular.z = x, yaw
    return msg


def armed(mode='manual'):
    state = State(mode)
    state.reset()
    assert state.arm()
    return state


def test_startup_is_latched_and_discarded_commands_never_replay():
    state = State()
    state.accept('joystick', command(), 1.)
    assert not state.arm()
    assert state.selected(1.).linear.x == 0.
    state.reset()
    state.arm()
    assert state.selected(1.1).linear.x == 0.
    state.accept('joystick', command(), 1.11)
    assert state.selected(1.12).linear.x == .1


def test_stop_requires_reset_arm_and_new_input():
    state = armed()
    state.accept('joystick', command(), 1.)
    state.stop('operator stop')
    state.accept('joystick', command(), 1.1)
    assert not state.arm()
    state.reset()
    state.arm()
    assert state.selected(1.11).linear.x == 0.


def test_manual_mode_excludes_navigation_and_calibration():
    state = armed()
    for source in ('navigation', 'calibration', 'wall', 'behavior'):
        state.accept(source, command(), 1.)
    assert state.selected(1.1).linear.x == 0.


def test_calibration_mode_excludes_other_producers():
    state = armed('calibration')
    state.accept('joystick', command(.2), 1.)
    state.accept('navigation', command(.2), 1.)
    assert state.selected(1.01).linear.x == 0.
    state.accept('calibration', command(.1), 1.02)
    assert state.selected(1.03).linear.x == .1


def test_expired_moving_override_cannot_fall_back_to_cached_navigation():
    state = armed('navigation')
    state.accept('joystick', command(.2), 1.)
    assert state.selected(1.01).linear.x == .2
    state.accept('navigation', command(.1), 1.19)
    assert state.selected(1.21).linear.x == 0.
    assert state.latched


def test_normal_explicit_zero_releases_override_without_caching_motion():
    state = armed('navigation')
    state.accept('joystick', command(.2), 1.)
    state.selected(1.)
    state.accept('joystick', command(0.), 1.1)
    assert state.selected(1.1).linear.x == 0.
    assert not state.latched


@pytest.mark.parametrize('value', [float('nan'), float('inf'), -float('inf')])
def test_nonfinite_input_stops_even_with_another_fresh_source(value):
    state = armed('autonomy')
    state.accept('navigation', command(.1), 1.)
    state.accept('joystick', command(value), 1.)
    assert state.latched and state.selected(1.).linear.x == 0.


def test_unsupported_axes_are_rejected():
    state = armed()
    msg = command()
    msg.linear.y = .1
    state.accept('joystick', msg, 1.)
    assert state.latched


def test_old_stop_release_cannot_clear_a_newer_revocation():
    import json
    from types import SimpleNamespace
    from std_msgs.msg import String
    faults=[]
    node=SimpleNamespace(external_stops={},signal_stop=faults.append)
    callback=MODULE.DriveCommandAuthority.on_stop_request
    callback(node,String(data=json.dumps({'source':'gui-1','sequence':5,'asserted':True})))
    callback(node,String(data=json.dumps({'source':'gui-1','sequence':4,'asserted':False})))
    assert node.external_stops['gui-1']['asserted']
    callback(node,String(data=json.dumps({'source':'gui-1','sequence':6,'asserted':False})))
    assert not node.external_stops['gui-1']['asserted']
    assert faults==['external stop asserted']  # False is not a reset/arm operation.


@pytest.mark.parametrize('sign', [-1., 1.])
def test_joystick_normal_turbo_and_full_turn_range(sign):
    for speed in (1., 1.5):
        output = MODULE.limited_output(command(sign * speed, sign * 2.5), 'joystick')
        assert output.linear.x == sign * speed
        assert output.angular.z == sign * 2.5
    output = MODULE.limited_output(command(sign * 3., sign * 4.), 'joystick')
    assert output.linear.x == sign * 1.5
    assert output.angular.z == sign * 2.5


@pytest.mark.parametrize('source', ['navigation', 'behavior', 'wall', 'calibration', None])
def test_other_sources_retain_commissioning_limits(source):
    output = MODULE.limited_output(command(-1.5, 2.5), source)
    assert output.linear.x == -.25
    assert output.angular.z == .35


def test_joystick_override_release_does_not_raise_navigation_limit():
    state = armed('navigation')
    state.accept('joystick', command(1.), 1.)
    msg = state.selected(1.01)
    assert MODULE.limited_output(msg, state.source).linear.x == 1.
    state.disarm()
    assert MODULE.limited_output(state.selected(1.02), state.source).linear.x == 0.
    assert state.arm()
    state.accept('navigation', command(1.), 1.03)
    msg = state.selected(1.04)
    assert MODULE.limited_output(msg, state.source).linear.x == .25


def test_invalid_manual_output_is_zero():
    output = MODULE.limited_output(command(float('nan'), 1.), 'joystick')
    assert output.linear.x == output.angular.z == 0.
