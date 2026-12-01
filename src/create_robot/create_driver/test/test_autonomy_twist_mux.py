import importlib.util
from pathlib import Path
import sys

from geometry_msgs.msg import Twist


SCRIPT = Path(__file__).parents[1] / 'scripts' / 'autonomy_twist_mux.py'
SPEC = importlib.util.spec_from_file_location('autonomy_twist_mux', SCRIPT)
MODULE = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = MODULE
SPEC.loader.exec_module(MODULE)


def state(priority, received_at, timeout=0.5):
    result = MODULE.InputState(priority, timeout)
    result.message = Twist()
    result.received_at = received_at
    return result


def test_highest_priority_fresh_input_wins():
    inputs = {
        'navigation': state(10, 1.0),
        'wall': state(20, 1.0),
        'joystick': state(100, 1.0),
    }
    assert MODULE.AutonomyTwistMux.select_source(inputs, 1.2) == 'joystick'


def test_stale_high_priority_input_releases_lower_priority_input():
    inputs = {
        'navigation': state(10, 1.0),
        'wall': state(20, 0.0),
    }
    assert MODULE.AutonomyTwistMux.select_source(inputs, 1.2) == 'navigation'


def test_no_fresh_input_returns_none():
    assert MODULE.AutonomyTwistMux.select_source({'wall': state(20, 0.0)}, 1.0) is None


def test_future_receipt_is_rejected_after_clock_jump():
    assert MODULE.AutonomyTwistMux.select_source({'nav': state(10, 10.0)}, 1.0) is None
