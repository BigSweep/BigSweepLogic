import importlib.util
from pathlib import Path

import pytest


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
    assert Driver.body_clearance_for_rays([1.0], [0.0]) == pytest.approx(0.19)
