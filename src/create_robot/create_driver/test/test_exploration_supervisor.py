import importlib.util
from pathlib import Path

import pytest


SCRIPT = Path(__file__).parents[1] / 'scripts' / 'exploration_supervisor.py'
SPEC = importlib.util.spec_from_file_location('exploration_supervisor', SCRIPT)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)
Supervisor = MODULE.ExplorationSupervisor


def test_traversal_timeout_scales_with_global_path_length():
    timeout = Supervisor.traversal_timeout(30.0, 0.12, 2.0, 60.0, 600.0)
    assert timeout == pytest.approx(500.0)


def test_short_path_receives_minimum_allowance():
    timeout = Supervisor.traversal_timeout(1.0, 0.12, 2.0, 60.0, 600.0)
    assert timeout == 60.0


def test_very_long_path_is_bounded():
    timeout = Supervisor.traversal_timeout(200.0, 0.12, 2.0, 60.0, 1800.0)
    assert timeout == 1800.0


def test_missing_path_cost_receives_maximum_allowance():
    timeout = Supervisor.traversal_timeout(None, 0.12, 2.0, 60.0, 1800.0)
    assert timeout == 1800.0


def test_replacement_requires_materially_shorter_path():
    assert Supervisor.replacement_is_material(100.0, 60.0, 0.40)
    assert not Supervisor.replacement_is_material(100.0, 61.0, 0.40)


def test_replacement_rejects_missing_or_nonfinite_costs():
    assert not Supervisor.replacement_is_material(None, 10.0, 0.40)
    assert not Supervisor.replacement_is_material(10.0, float('nan'), 0.40)
