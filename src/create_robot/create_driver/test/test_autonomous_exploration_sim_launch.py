import importlib.util
from pathlib import Path

from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch_ros.actions import Node


LAUNCH_FILE = (
    Path(__file__).parents[1] / 'launch' / 'autonomous_exploration_sim.launch.py'
)
SPEC = importlib.util.spec_from_file_location(
    'autonomous_exploration_sim_launch', LAUNCH_FILE
)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


def test_simulation_launch_has_operator_arguments():
    description = MODULE.generate_launch_description()
    arguments = {
        entity.name
        for entity in description.entities
        if isinstance(entity, DeclareLaunchArgument)
    }
    assert {
        'headless', 'use_rviz', 'wall_clearance', 'wall_speed',
        'attach_to_simulation', 'wall_command_topic',
    } <= arguments


def test_simulation_launch_wires_all_exploration_nodes():
    description = MODULE.generate_launch_description()
    assert any(
        isinstance(entity, IncludeLaunchDescription)
        for entity in description.entities
    )
    executables = {
        entity.node_executable
        for entity in description.entities
        if isinstance(entity, Node)
    }
    assert {
        'autonomy_twist_mux.py',
        'opencv_hallway_mapping_driver.py',
        'mapping_progress_monitor.py',
        'traveled_path_publisher.py',
        'frontier_selector.py',
        'exploration_supervisor.py',
        'rviz2',
    } <= executables
