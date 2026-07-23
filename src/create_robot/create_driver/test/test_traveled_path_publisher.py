import importlib.util
from pathlib import Path


SCRIPT = Path(__file__).parents[1] / 'scripts' / 'traveled_path_publisher.py'
SPEC = importlib.util.spec_from_file_location('traveled_path_publisher', SCRIPT)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


def test_first_position_is_retained():
    assert MODULE.moved_enough(None, (1.0, 2.0), 0.05)


def test_small_motion_is_filtered():
    assert not MODULE.moved_enough((0.0, 0.0), (0.03, 0.04), 0.051)


def test_minimum_motion_is_retained():
    assert MODULE.moved_enough((0.0, 0.0), (0.03, 0.04), 0.05)
