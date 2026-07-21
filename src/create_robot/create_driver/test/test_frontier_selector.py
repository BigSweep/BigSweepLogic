import importlib.util
import math
from pathlib import Path

import pytest
from nav_msgs.msg import Path as NavPath
from geometry_msgs.msg import PoseStamped


SCRIPT = Path(__file__).parents[1] / 'scripts' / 'frontier_selector.py'
SPEC = importlib.util.spec_from_file_location('frontier_selector', SCRIPT)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


def test_frontier_cells_are_clustered():
    data = [
        100, 100, 100, 100, 100,
        100, 0, 0, -1, -1,
        100, 0, 0, -1, -1,
        100, 100, 100, 100, 100,
    ]
    clusters = MODULE.frontier_clusters(data, 5, 4, minimum_size=2)
    assert len(clusters) == 1
    assert set(clusters[0]) == {(1, 2), (2, 2)}


def test_small_frontier_is_rejected():
    data = [100, 100, 100, 100, 0, -1, 100, 100, 100]
    assert MODULE.frontier_clusters(data, 3, 3, minimum_size=2) == []


def test_path_length_uses_all_segments():
    path = NavPath()
    for x, y in ((0.0, 0.0), (0.3, 0.4), (0.6, 0.8)):
        pose = PoseStamped()
        pose.pose.position.x = x
        pose.pose.position.y = y
        path.poses.append(pose)
    assert MODULE.path_length(path) == pytest.approx(1.0)


def directional_value(goal):
    return MODULE.directional_frontier_value(
        (0.0, 0.0, 0.0), goal, 4.0, 12.0, 30.0, 8.0
    )[0]


def test_forward_frontier_beats_equal_rear_frontier():
    assert directional_value((3.0, 0.0)) > directional_value((-3.0, 0.0))


def test_frontier_around_wall_stays_ahead_of_robot():
    reward, projection, alignment = MODULE.directional_frontier_value(
        (0.0, 0.0, 0.0), (2.0, 3.0), 4.0, 12.0, 30.0, 8.0
    )
    assert reward > 0.0
    assert projection == pytest.approx(2.0)
    assert alignment > 0.0


def test_large_rear_cluster_uses_diminishing_information_gain():
    forward_score = 2.0 * 3.0 ** 0.5 + directional_value((3.0, 0.0))
    rear_score = 2.0 * 100.0 ** 0.5 + directional_value((-3.0, 0.0))
    assert forward_score > rear_score


def test_opencv_clearance_map_marks_open_cell_clearance():
    data = [
        100, 100, 100, 100, 100,
        100, 0, 0, 0, 100,
        100, 0, 0, 0, 100,
        100, 0, 0, 0, 100,
        100, 100, 100, 100, 100,
    ]
    clearance = MODULE.obstacle_clearance_map(data, 5, 5)
    assert clearance[2, 2] > clearance[1, 1]


def test_unknown_space_is_not_misclassified_as_an_obstacle():
    clearance = MODULE.obstacle_clearance_map([-1, 0, 0, 100], 4, 1)
    assert clearance[0, 0] > clearance[0, 2]


def test_established_heading_uses_recent_motion_not_instantaneous_yaw():
    history = [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0)]
    heading = MODULE.established_travel_heading(
        history, (2.0, 0.0, math.pi), 1.0
    )
    assert heading == pytest.approx(0.0)


def test_path_around_right_angle_remains_forward():
    path = NavPath()
    for x, y in ((0.0, 0.0), (0.8, 0.0), (1.0, 0.3), (1.0, 2.0)):
        pose = PoseStamped()
        pose.pose.position.x = x
        pose.pose.position.y = y
        path.poses.append(pose)
    projection, alignment = MODULE.path_forward_metrics(
        path, (0.0, 0.0, 0.0), 0.0
    )
    assert projection >= 1.0
    assert alignment > 0.9


def test_path_that_begins_with_uturn_is_not_forward():
    path = NavPath()
    for x, y in ((0.0, 0.0), (-0.8, 0.0), (-1.0, 1.0)):
        pose = PoseStamped()
        pose.pose.position.x = x
        pose.pose.position.y = y
        path.poses.append(pose)
    _, alignment = MODULE.path_forward_metrics(path, (0.0, 0.0, 0.0), 0.0)
    assert alignment < 0.0
