import math

import numpy as np
import pytest

from sweeper_geometry.controller import HallwayController
from sweeper_geometry.geometry import Envelope, fit_wall, front_clearance, scan_points, swept_clear
from sweeper_geometry.safety import Freshness, VelocityGate


def room(front=8.0, left=2.0, right=-2.0):
    angles = np.linspace(-math.pi, math.pi, 721)
    c, s = np.cos(angles), np.sin(angles)
    with np.errstate(divide='ignore', invalid='ignore'):
        ranges = np.minimum(np.where(c > 0, front / c, -5.0 / c),
                            np.where(s > 0, left / s, right / s))
    return scan_points(ranges, -math.pi, math.pi / 360, 0.05, 20.0)


def test_fit_parallel_walls_and_front_boundary():
    points = room()
    left, right = fit_wall(points, 1), fit_wall(points, -1)
    assert left.y == pytest.approx(2.0)
    assert right.y == pytest.approx(-2.0)
    assert right.heading == pytest.approx(0.0, abs=1e-8)
    assert right.span >= 0.7
    assert front_clearance(points) == pytest.approx(6.95)


def test_sparse_short_or_nonparallel_surface_is_not_a_wall():
    assert fit_wall(np.array([[1., -1.], [1.1, -1.]]), -1) is None
    points = np.column_stack((np.linspace(1., 1.1, 30), np.full(30, -1.0)))
    assert fit_wall(points, -1) is None


@pytest.mark.parametrize('value', [math.nan, math.inf, -math.inf, 0.0])
def test_unknown_scan_cannot_be_free_space(value):
    with pytest.raises(ValueError):
        scan_points([value] * 720, -math.pi, math.pi / 360, .05, 12)


def test_missing_side_coverage_rejected_even_with_clear_front():
    values = np.full(720, 4.0)
    values[0:150] = math.nan
    with pytest.raises(ValueError, match='coverage'):
        scan_points(values, -math.pi, math.pi / 360, .05, 12)


def test_finite_known_geometry_moves_and_centers_with_correct_sign():
    controller = HallwayController()
    decision = controller.decide(room(), 0, 1)
    assert decision.state == 'CENTER'
    assert 0 < decision.v <= .20
    assert decision.w > 0  # Footprint is asymmetric: center its swept width.
    left_shifted = controller.decide(room(left=1.5, right=-2.5), 0, 1.05)
    assert left_shifted.w < 0


def test_noise_is_bounded_and_repeatable():
    points = room()
    noisy = points + np.random.default_rng(42).normal(0., .01, points.shape)
    first = HallwayController().decide(noisy, 0., 1.)
    second = HallwayController().decide(noisy, 0., 1.)
    assert first == second
    assert first.v > 0


def test_turns_disabled_by_default():
    decision = HallwayController().decide(room(front=2), 0., 1.)
    assert decision.state == 'CORNER_HOLD'
    assert decision.v == decision.w == 0


def test_enabled_turn_requires_full_free_sweep_and_completes():
    controller = HallwayController(enable_turns=True)
    decision = controller.decide(room(front=2), 0., 1.)
    assert decision.state == 'TURN'
    assert decision.v == 0 and decision.w < 0
    finished = controller.decide(room(), -math.pi / 2, 8.)
    assert finished.state == 'REACQUIRE'
    assert finished.v == finished.w == 0


def test_near_body_obstacle_forces_hold():
    points = np.vstack((room(), [[.5, 0.]]))
    decision = HallwayController(enable_turns=True).decide(points, 0., 1.)
    assert decision.v == decision.w == 0
    assert not swept_clear(points, .2, 0.)


def test_turn_sweep_rejects_corner_obstacle_outside_initial_box():
    # Obstacle starts outside the body but intersects the rotating front corner.
    points = np.array([[.9, .8]])
    assert swept_clear(points, 0., 0., margin=0.)
    assert not swept_clear(points, 0., .35, delay=0.4, angular_braking=.1)


def test_speed_envelope_includes_stopping_distance():
    points = np.array([[1.5, 0.]])
    assert swept_clear(points, .05, 0.)
    assert not swept_clear(points, .25, 0., braking=.1)
    assert Envelope().radius == pytest.approx(1.1423659658795864)


def test_guard_rejects_duplicates_backwards_and_freezes():
    guard = Freshness()
    assert guard.accept(9.9, 10., 100.)
    assert guard.current(10., 100.1)
    assert not guard.current(10., 100.5)
    assert not guard.current(8., 100.1)
    assert not guard.accept(9.9, 10., 100.1)
    assert not guard.current(10., 100.1)


@pytest.mark.parametrize('stamp', [0., 8., 10.1, math.nan])
def test_guard_rejects_invalid_acquisition_stamps(stamp):
    assert not Freshness().accept(stamp, 10., 100.)


def test_gate_starts_disarmed_and_ignores_pre_arm_commands():
    gate = VelocityGate()
    gate.receive(.2, 0., 100., 10., 10.)
    assert gate.tick(room(), True, 100.) == (0., 0.)
    assert gate.arm(True, True, 100.1)
    assert gate.tick(room(), True, 100.1) == (0., 0.)
    gate.receive(.2, 0., 100.2, 10.2, 10.2)
    assert gate.tick(room(), True, 100.2) == (.2, 0.)


def test_gate_sensor_loss_latches_and_recovery_cannot_replay_commands():
    gate = VelocityGate()
    assert gate.arm(True, True, 100.)
    gate.receive(.2, 0., 100.1, 10.1, 10.1)
    assert gate.tick(room(), False, 100.1) == (0., 0.)
    assert gate.latched
    assert not gate.arm(True, True, 100.2)
    assert not gate.reset(True, False)
    assert gate.reset(True, True)
    assert gate.arm(True, True, 100.3)
    assert gate.tick(room(), True, 100.3) == (0., 0.)


def test_gate_immediate_estop_and_timeout():
    gate = VelocityGate()
    gate.arm(True, True, 100.)
    gate.receive(.2, 0., 100., 10., 10.)
    assert gate.tick(room(), True, 100.4) == (0., 0.)
    assert gate.latched and gate.command is None
    gate.reset(True, True)
    gate.arm(True, True, 100.5)
    gate.halt('operator stop')
    assert gate.tick(room(), True, 100.5) == (0., 0.)


@pytest.mark.parametrize('v,w', [(math.nan, 0.), (.3, 0.), (-.1, 0.), (0., .5)])
def test_nonfinite_reverse_or_excessive_commands_latch_stop(v, w):
    gate = VelocityGate()
    gate.arm(True, True, 100.)
    gate.receive(v, w, 100., 10., 10.)
    assert gate.latched
    assert gate.tick(room(), True, 100.) == (0., 0.)


def test_gate_rechecks_obstacles_independent_of_navigator():
    gate = VelocityGate()
    gate.arm(True, True, 100.)
    gate.receive(.2, 0., 100., 10., 10.)
    assert gate.tick(np.vstack((room(), [[1.2, 0.]])), True, 100.) == (0., 0.)
    assert gate.latched


def test_turn_timeout_requires_explicit_controller_reset():
    controller = HallwayController(enable_turns=True)
    assert controller.decide(room(front=2), 0., 1.).state == 'TURN'
    assert controller.decide(room(front=2), 0., 14.).state == 'FAULT'
    assert controller.decide(room(), 0., 15.).state == 'FAULT'
    controller.reset()
    assert controller.decide(room(), 0., 16.).v > 0


def test_experimental_footprint_matches_existing_nav2_geometry():
    from pathlib import Path
    import yaml
    source = Path(__file__).parents[2]
    params = yaml.safe_load((source / 'sweeper_geometry/config/geometry.yaml').read_text())
    front, rear, left, right = params['/**']['ros__parameters']['footprint']
    expected = {(front, left), (front, right), (rear, right), (rear, left)}
    nav2 = yaml.safe_load((source / 'create_robot/create_driver/config/nav2_params.yaml').read_text())
    for name in ('local_costmap', 'global_costmap'):
        polygon = yaml.safe_load(nav2[name][name]['ros__parameters']['footprint'])
        assert {tuple(point) for point in polygon} == expected


def test_angled_wall_clearance_uses_nearest_corner():
    from sweeper_geometry.geometry import Wall, wall_gap
    parallel = wall_gap(Wall(-1.45, 0., 2., .0, 50), -1)
    angled = wall_gap(Wall(-1.45, .35, 2., .0, 50), -1)
    assert parallel == pytest.approx(1.)
    assert angled < parallel


def test_lost_right_wall_holds_instead_of_switching_sides():
    points = room()
    points = points[points[:, 1] > 0.]
    decision = HallwayController().decide(points, 0., 1.)
    assert decision.state == 'REFERENCE_LOST'
    assert decision.v == decision.w == 0


def test_unbounded_scan_layout_is_rejected():
    with pytest.raises(ValueError, match='layout'):
        scan_points([4.] * 100000, -math.pi, .001, .05, 12.)
