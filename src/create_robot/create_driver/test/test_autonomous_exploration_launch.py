import importlib.util
from pathlib import Path

from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription


LAUNCH_FILE = (
    Path(__file__).parents[1] / 'launch' / 'autonomous_exploration.launch.py'
)
SPEC = importlib.util.spec_from_file_location('autonomous_exploration_launch', LAUNCH_FILE)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


def test_dedicated_launch_exposes_safety_critical_tuning():
    description = MODULE.generate_launch_description()
    arguments = {
        entity.name
        for entity in description.entities
        if isinstance(entity, DeclareLaunchArgument)
    }
    assert {
        'wall_clearance',
        'wall_speed',
        'minimum_new_area',
        'expected_traversal_speed',
        'maximum_traversal_timeout',
    } <= arguments


def test_dedicated_launch_includes_complete_mapping_stack():
    description = MODULE.generate_launch_description()
    includes = [
        entity for entity in description.entities
        if isinstance(entity, IncludeLaunchDescription)
    ]
    assert len(includes) == 1
    launch_arguments = dict(includes[0].launch_arguments)
    assert launch_arguments['use_nav2'] == 'true'
    assert launch_arguments['use_opencv_mapping_driver'] == 'true'
    assert launch_arguments['use_mapping_progress_monitor'] == 'true'
    assert launch_arguments['use_frontier_selector'] == 'true'
    assert launch_arguments['use_exploration_supervisor'] == 'true'
