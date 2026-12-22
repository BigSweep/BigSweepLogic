"""Non-actuating regressions for encoder-balanced calibration."""
from collections import deque
from types import SimpleNamespace

import pytest
from robot_run_manager.linear_calibration import LinearCalibration, WheelBalance, parse_args


def test_defaults_use_guarded_input_and_bounded_forward_distance():
    args = parse_args([])
    assert args.target_distance == 1.
    assert args.topic == '/cmd_vel_calibration'
    assert args.linear_speed == .08
    assert args.duration > args.target_distance/args.linear_speed


@pytest.mark.parametrize('args', [
    ['--target-distance', 'nan'], ['--target-distance', '-1'],
    ['--target-distance', '6'], ['--linear-speed', 'inf'],
    ['--linear-speed', '-.1'], ['--duration', '0'],
    ['--physical', '--topic', '/drive/cmd_vel'],
])
def test_invalid_or_bypassing_requests_rejected(args):
    with pytest.raises(SystemExit):
        parse_args(args)


@pytest.mark.parametrize('left,right', [(.03, 0.), (-.01, 0.), (float('nan'), 0.), (1.04, 1.04)])
def test_bad_encoder_travel_stops(left, right):
    with pytest.raises(ValueError):
        WheelBalance(1., .08).command(left, right, .05)


def test_target_stops_both_commands():
    assert WheelBalance(1., .08).command(1., 1., .05) == (0., 0.)


def test_feedback_reduces_mismatch_with_unequal_motor_response():
    c = WheelBalance(1., .08)
    left = right = 0.
    vl = vr = 0.
    largest = 0.
    for _ in range(1600):
        v,w = c.command(left, right, .05, (vl,vr))
        if (left+right)/2 >= 1.:
            break
        # Driver convention: positive angular input slows forward left wheel.
        vl = .12*(v-w*.57/2)*.90
        vr = .12*(v+w*.57/2)
        left += vl*.05
        right += vr*.05
        largest = max(largest, abs(left-right))
    assert (left+right)/2 >= 1.
    assert abs(left-right) < .005
    assert largest < .02


def test_encoder_overspeed_aborts():
    with pytest.raises(ValueError):
        WheelBalance(1., .08).command(.1, .1, .05, (.3,.1))


@pytest.mark.parametrize('direction', [1, -1], ids=['right_catches_up', 'left_catches_up'])
def test_release_correction_before_wheels_cross(direction):
    """Approximate the 16:46 run and mirror it for the opposite wheel."""
    control = WheelBalance(1., .08)
    control.previous_speed = .12
    control.trim = direction * .05
    # A 13 mm lead closes at 10 mm/s while both encoders advance.
    for step in range(27):
        lead = .07 + .0015 * step
        follower = .057 + .002 * step
        travel = (lead, follower)[::direction]
        speeds = (.03, .04)[::direction]
        v, w = control.command(*travel, .05, speeds)
        if step == 0:
            assert direction * w > 0
        if step == 16:  # 5 mm remaining
            assert v < .18
        if step >= 25:  # Last 0.5 mm and crossover
            assert direction * w < 0
            assert abs(control.trim) < .01


@pytest.mark.parametrize('drag_side,delay,slow_gain,fast_gain,threshold,peak_limit', [
    ('right', 3, .13, .25, .08, .015),
    ('left', 3, .13, .25, .08, .015),
    ('changes', 3, .13, .25, .08, .015),
    ('right', 15, .19, .22, 0., .018),
])
def test_balance_with_breakaway_friction_and_delayed_response(
        drag_side, delay, slow_gain, fast_gain, threshold, peak_limit):
    """Model breakaway friction or longer command latency with mild unequal gains."""
    control = WheelBalance(1., .08)
    pending = deque([(0., 0.)] * delay)
    positions, speeds, filtered = [0., 0.], [0., 0.], [0., 0.]
    peak = 0.
    dt = .05
    for step in range(2300):
        v, w = control.command(*positions, dt, filtered)
        assert 0 <= v <= .25 and abs(w) <= .35
        if sum(positions) / 2 >= 1.:
            assert (v, w) == (0., 0.)
            break
        commands = (v - w * .285, v + w * .285)
        assert min(commands) >= -1e-12 and max(commands) <= .34
        pending.append(commands)
        slow = int(drag_side == 'right' or (drag_side == 'changes' and step >= 30))
        for i, value in enumerate(pending.popleft()):
            requested = slow_gain * max(0., value - threshold) if i == slow else fast_gain * value
            speeds[i] += .25 * (requested - speeds[i])
            positions[i] += speeds[i] * dt
            filtered[i] = .4 * speeds[i] + .6 * filtered[i]
        peak = max(peak, abs(positions[0] - positions[1]))
    else:
        pytest.fail('Did not complete within calibration timeout')
    assert peak < peak_limit
    assert abs(positions[0] - positions[1]) < .005


@pytest.mark.parametrize('slow', [0, 1], ids=['left', 'right'])
def test_restart_from_recorded_gap_with_static_friction(slow):
    """Use the Dec 15 stall state and a synthetic breakaway threshold."""
    control = WheelBalance(1., .08)
    control.previous_speed = .09
    travel = [.11839, .11839]
    travel[slow] = .10597
    speeds = [0., 0.]
    # The bag shows no movement at 180. The model assumes the loaded
    # wheel starts above 220 and keeps rolling down to 110 native units.
    for step in range(100):
        v, w = control.command(*travel, .05, speeds)
        commands = [v - .285 * w, v + .285 * w]
        assert 0 < min(commands) and max(commands) <= .34
        assert v <= .25 and abs(w) <= .35
        threshold = .11 if speeds[slow] > 0 else .22
        speeds[slow] = .17 * commands[slow] if commands[slow] > threshold else 0.
        speeds[1 - slow] = .22 * commands[1 - slow]
        travel = [x + speed * .05 for x, speed in zip(travel, speeds)]
        if abs(travel[0] - travel[1]) < .005:
            break
    assert min(travel) > .11839
    assert abs(travel[0] - travel[1]) < .005


def test_speed_correction_cannot_override_endpoint_or_mismatch_stop():
    control = WheelBalance(1., .08)
    for _ in range(30):
        control.command(.11839, .10597, .05)
    with pytest.raises(ValueError, match='mismatch'):
        control.command(.127, .10597, .05)
    assert control.command(1.007, .995, .05) == (0., 0.)


def test_stalled_right_wheel_cannot_be_masked_by_left_progress(monkeypatch):
    import robot_run_manager.linear_calibration as module
    monkeypatch.setattr(module.time, 'monotonic', lambda: 10.)
    stopped = []
    node = SimpleNamespace(
        state='driving', last_tick=9.95, started=4., last_progress=4., progress=0.,
        load_geometry=lambda: None, latest=(10., (.012, 0.)), baseline=(0., 0.),
        publisher=SimpleNamespace(get_subscription_count=lambda: 1),
        args=SimpleNamespace(physical=False, duration=115.),
        finish=lambda *args: stopped.append(args))
    LinearCalibration.update(node)
    assert stopped[0][1] and 'progress' in stopped[0][0]


def test_stale_feedback_aborts_without_nonzero_publish(monkeypatch):
    import robot_run_manager.linear_calibration as module
    monkeypatch.setattr(module.time, 'monotonic', lambda: 10.)
    messages, stopped = [], []
    node = SimpleNamespace(state='driving',last_tick=9.95,
        load_geometry=lambda:None,latest=(9.,(.1,.1)),
        publisher=SimpleNamespace(get_subscription_count=lambda:1,publish=messages.append),
        args=SimpleNamespace(physical=False),finish=lambda *a:stopped.append(a))
    LinearCalibration.update(node)
    assert stopped and stopped[0][1] is True
    assert not messages


def test_live_joint_mapping_uses_names_not_array_order(monkeypatch):
    import robot_run_manager.linear_calibration as module
    monkeypatch.setattr(module.time, 'monotonic', lambda: 10.)
    node = SimpleNamespace(state='waiting',geometry=(.112,1.,-1.,['left','right']),
        last_header=None,latest=None,get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=10_000_000_000)),
        finish=lambda *a:pytest.fail(str(a)))
    msg=SimpleNamespace(name=['right','left'],position=[-2.,2.],
        header=SimpleNamespace(stamp=SimpleNamespace(sec=10,nanosec=0)))
    LinearCalibration.joints(node,msg)
    assert node.latest[1] == pytest.approx((.224,.224))


def test_disarm_requested_when_stopping(monkeypatch):
    import robot_run_manager.linear_calibration as module
    monkeypatch.setattr(module.time, 'monotonic', lambda: 10.)
    messages,requests=[],[]
    node=SimpleNamespace(state='stopping',last_tick=9.95,stop_since=9.9,baseline=None,
        publisher=SimpleNamespace(publish=messages.append),args=SimpleNamespace(physical=True),
        disarmed=False,disarm_future=None,
        enable=SimpleNamespace(service_is_ready=lambda:True,call_async=lambda req:requests.append(req)))
    LinearCalibration.update(node)
    assert messages[0].linear.x == messages[0].angular.z == 0.
    assert requests[0].data is False


def test_gui_passes_selected_distance_through_guarded_path(monkeypatch):
    import time
    from robot_run_manager import main as module
    calls=[]
    monkeypatch.setattr(module.QInputDialog,'getDouble',lambda *a:(1.75,True))
    window=SimpleNamespace(_is_real_robot_role=lambda:True,
        drive_state={'state':'ARMED','mode':'calibration'},drive_state_received=time.monotonic(),
        _is_running=lambda name:False,_calibration_command_topic=lambda:'/cmd_vel_calibration',
        _confirm_motion_test=lambda *a:True,_mark_calibration_event=lambda *a:None,
        _start_process=lambda *a:calls.append(a))
    module.RunManagerWindow.start_linear_calibration(window)
    arguments=calls[0][2]
    assert arguments[arguments.index('--target-distance')+1]=='1.75'
    assert '--physical' in arguments
    assert arguments[arguments.index('--topic')+1]=='/cmd_vel_calibration'


def test_cancelled_distance_prompt_does_not_start_motion(monkeypatch):
    from robot_run_manager import main as module
    monkeypatch.setattr(module.QInputDialog,'getDouble',lambda *a:(1.,False))
    window=SimpleNamespace(_is_real_robot_role=lambda:False,_is_running=lambda name:False)
    module.RunManagerWindow.start_linear_calibration(window)
