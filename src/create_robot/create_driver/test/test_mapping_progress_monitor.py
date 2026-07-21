import importlib.util
from pathlib import Path

import pytest
from nav_msgs.msg import OccupancyGrid


SCRIPT = Path(__file__).parents[1] / 'scripts' / 'mapping_progress_monitor.py'
SPEC = importlib.util.spec_from_file_location('mapping_progress_monitor', SCRIPT)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)
Metrics = MODULE.MappingProgressMetrics


def make_map(data, resolution=0.5):
    msg = OccupancyGrid()
    msg.info.width = len(data)
    msg.info.height = 1
    msg.info.resolution = resolution
    msg.data = data
    return msg


def test_newly_known_cells_are_converted_to_area():
    metrics = Metrics(progress_window=25.0, motion_window=10.0)
    metrics.update_map(make_map([-1, -1, 0, 100]), 0.0)
    metrics.update_map(make_map([0, -1, 0, 100]), 25.0)
    assert metrics.newly_known_area == pytest.approx(0.25)


def test_known_cell_changes_are_not_new_information():
    metrics = Metrics(progress_window=25.0, motion_window=10.0)
    metrics.update_map(make_map([0, 0, -1]), 0.0)
    metrics.update_map(make_map([100, 0, -1]), 25.0)
    assert metrics.newly_known_area == 0.0


def test_map_expansion_uses_net_known_cell_growth():
    metrics = Metrics(progress_window=25.0, motion_window=10.0)
    metrics.update_map(make_map([0, 0, -1]), 0.0)
    metrics.update_map(make_map([-1, 0, 0, 0]), 25.0)
    assert metrics.newly_known_area == pytest.approx(0.25)


def test_motion_distance_accumulates_path_length():
    metrics = Metrics(progress_window=25.0, motion_window=10.0)
    metrics.update_pose(0.0, 0.0, 0.0)
    metrics.update_pose(0.3, 0.4, 5.0)
    metrics.update_pose(0.6, 0.8, 10.0)
    assert metrics.motion_distance == pytest.approx(1.0)
