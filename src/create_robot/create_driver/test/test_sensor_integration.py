"""Resolve launch modes without starting any hardware or motor processes."""
import importlib.util
from pathlib import Path

import pytest
import yaml
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.utilities import perform_substitutions, normalize_to_list_of_substitutions
from launch_ros.actions import Node

ROOT = Path(__file__).parents[1]


def resolve(filename, **settings):
    spec = importlib.util.spec_from_file_location('sensor_launch', ROOT / 'launch' / filename)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    description = module.generate_launch_description()
    context = LaunchContext()
    context.launch_configurations.update(settings)
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    return context, description.entities


@pytest.mark.parametrize('filename', [
    'rectangular_robot.launch.py', 'complete_robot_mapping.launch.py',
    'complete_robot_navigation.launch.py', 'complete_robot.launch.py',
])
@pytest.mark.parametrize('settings,relay,camera,ekf', [
    ({}, False, True, 'ekf_wheel_only.yaml'),
    ({'use_d455_imu': 'true'}, False, True, 'ekf_d455.yaml'),
    ({'use_d455_imu': 'false'}, False, True, 'ekf_wheel_only.yaml'),
    ({'use_d455': 'false'}, False, False, 'ekf_wheel_only.yaml'),
    ({'use_d455': 'false', 'use_relay': 'true'}, True, False, 'ekf_odom_imu.yaml'),
    ({'use_sim_time': 'true'}, False, False, 'ekf_odom_imu.yaml'),
])
def test_hardware_modes(filename, settings, relay, camera, ekf):
    context, actions = resolve(filename, **settings)
    relay_nodes = [a for a in actions if isinstance(a, Node)
                   and 'relay_controller' in perform_substitutions(context, normalize_to_list_of_substitutions(a.node_executable))]
    assert len(relay_nodes) == 1
    assert relay_nodes[0].condition.evaluate(context) is relay
    camera_includes = [a for a in actions if isinstance(a, IncludeLaunchDescription)
                       and dict(a.launch_arguments).get('serial_no') is not None]
    assert len(camera_includes) == 1
    assert camera_includes[0].condition.evaluate(context) is camera
    if filename != 'complete_robot.launch.py':
        assert context.launch_configurations['ekf_params_file'].endswith(ekf)
    # Resolve the actual Nav2 substitutions, checking camera disable leaves lidar intact.
    for action in actions:
        if not isinstance(action, IncludeLaunchDescription):
            continue
        arguments = dict(action.launch_arguments)
        if 'params_file' not in arguments:
            continue
        path = perform_substitutions(context, normalize_to_list_of_substitutions(arguments['params_file']))
        config = yaml.safe_load(Path(path).read_text())
        costmap = config['local_costmap']['local_costmap']['ros__parameters']
        assert costmap['d455_obstacle_layer']['enabled'] is camera
        assert costmap['voxel_layer']['observation_sources'] == 'scan'
        assert config['global_costmap']['global_costmap']['ros__parameters']['obstacle_layer']['observation_sources'] == 'scan'


def test_d455_ekf_uses_only_yaw_rate_and_no_legacy_imu():
    params = yaml.safe_load((ROOT / 'config/ekf_d455.yaml').read_text())['ekf_filter_node']['ros__parameters']
    assert params['imu0'] == '/camera/d455/imu'
    assert [i for i, enabled in enumerate(params['imu0_config']) if enabled] == [9, 10, 11]
    assert params['two_d_mode'] is True
    wheel = yaml.safe_load((ROOT / 'config/ekf_wheel_only.yaml').read_text())['ekf_filter_node']['ros__parameters']
    assert not any(key.startswith('imu') for key in wheel)


@pytest.mark.parametrize('filename', ['autonomous_exploration.launch.py', 'cleaning_bringup.launch.py'])
def test_wrapper_forwards_sensor_options(filename):
    context, actions = resolve(filename, use_relay='true', use_d455='false', use_d455_imu='false')
    includes = [a for a in actions if isinstance(a, IncludeLaunchDescription)
                and 'use_relay' in dict(a.launch_arguments)]
    assert len(includes) == 1
    arguments = dict(includes[0].launch_arguments)
    for name in ('use_relay', 'use_d455', 'use_d455_navigation', 'use_d455_rgbd', 'use_d455_imu', 'd455_serial', 'wheel_covariance_file'):
        assert perform_substitutions(context, normalize_to_list_of_substitutions(arguments[name])) == context.launch_configurations[name]


def test_shared_nav2_defaults_keep_camera_layer_disabled_for_simulation():
    params = yaml.safe_load((ROOT / 'config/nav2_params.yaml').read_text())
    assert params['local_costmap']['local_costmap']['ros__parameters']['d455_obstacle_layer']['enabled'] is False


@pytest.mark.parametrize('filename', ['complete_robot_navigation.launch.py', 'complete_robot_mapping.launch.py'])
def test_capture_only_does_not_enable_navigation_obstacle_source(filename):
    context, actions = resolve(filename, use_d455='true', use_d455_navigation='false', use_d455_rgbd='true')
    camera = next(a for a in actions if isinstance(a, IncludeLaunchDescription)
                  and 'enable_rgbd' in dict(a.launch_arguments))
    args = dict(camera.launch_arguments)
    assert perform_substitutions(context, normalize_to_list_of_substitutions(args['enable_rgbd'])) == 'true'
    assert perform_substitutions(context, normalize_to_list_of_substitutions(args['enable_navigation_cloud'])) == 'false'
    assert args['enable_pointcloud'] == 'false'
    for action in actions:
        if isinstance(action, IncludeLaunchDescription) and 'params_file' in dict(action.launch_arguments):
            path = perform_substitutions(context, normalize_to_list_of_substitutions(dict(action.launch_arguments)['params_file']))
            config = yaml.safe_load(Path(path).read_text())
            costmap = config['local_costmap']['local_costmap']['ros__parameters']
            assert costmap['d455_obstacle_layer']['enabled'] is False
            assert costmap['d455_obstacle_layer']['d455_points']['topic'] == '/camera/d455/navigation/points'


@pytest.mark.parametrize('filename', [
    'rectangular_robot.launch.py', 'complete_robot_mapping.launch.py',
    'complete_robot_navigation.launch.py',
])
@pytest.mark.parametrize('use_ekf', ['true', 'false'])
def test_effective_driver_odom_and_tf_ownership(filename, use_ekf):
    from launch_ros.utilities import evaluate_parameters
    context, actions = resolve(filename, use_ekf=use_ekf)
    driver = next(a for a in actions if isinstance(a, Node)
                  and perform_substitutions(context, normalize_to_list_of_substitutions(
                      a.node_executable)) == 'generic_motor_driver')
    # Humble exposes expanded rules only after substitution/execute. Inspect
    # normalized rules here to avoid executing launch actions or hardware.
    rules = [(perform_substitutions(context, src), perform_substitutions(context, dst))
             for src, dst in driver._Node__remappings]
    assert ('odom', '/wheel/odometry' if use_ekf == 'true' else '/odom') in rules
    parameters = evaluate_parameters(context, driver._Node__parameters)
    inline = {}
    for item in parameters:
        if isinstance(item, dict):
            inline.update(item)
    assert inline['publish_tf'] is (use_ekf == 'false')
    ekf = next(a for a in actions if isinstance(a, Node)
               and perform_substitutions(context, normalize_to_list_of_substitutions(
                   a.node_executable)) == 'ekf_node')
    assert ekf.condition.evaluate(context) is (use_ekf == 'true')
    ekf_rules = [(perform_substitutions(context, src), perform_substitutions(context, dst))
                 for src, dst in ekf._Node__remappings]
    assert ('odometry/filtered', '/odom') in ekf_rules
    params = yaml.safe_load(Path(context.launch_configurations['ekf_params_file']).read_text())
    assert params['ekf_filter_node']['ros__parameters']['odom0'] == '/wheel/odometry'


@pytest.mark.parametrize('filename', [
    'rectangular_robot.launch.py', 'complete_robot_mapping.launch.py',
    'complete_robot_navigation.launch.py', 'complete_robot.launch.py',
    'generic_motor_driver.launch.py',
])
def test_every_physical_launch_has_one_common_authority(filename):
    context, actions=resolve(filename)
    names=[perform_substitutions(context,normalize_to_list_of_substitutions(a.node_executable))
           for a in actions if isinstance(a,Node)]
    assert names.count('generic_motor_driver')==1
    assert names.count('drive_command_authority.py')==1
    assert 'autonomy_twist_mux.py' not in names
    assert 'twist_mux' not in names


@pytest.mark.parametrize('settings,expected', [
    ({'use_nav2':'false','use_opencv_mapping_driver':'false'},'manual'),
    ({'use_nav2':'true','use_opencv_mapping_driver':'false'},'navigation'),
    ({'use_nav2':'false','use_opencv_mapping_driver':'true'},'wall'),
    ({'use_exploration_supervisor':'true'},'autonomy'),
])
def test_physical_mapping_resolves_the_requested_authority_mode(settings,expected):
    from launch_ros.utilities import evaluate_parameters
    context,actions=resolve('complete_robot_mapping.launch.py',**settings)
    authority=next(a for a in actions if isinstance(a,Node) and
        perform_substitutions(context,normalize_to_list_of_substitutions(a.node_executable))=='drive_command_authority.py')
    values={}
    for item in evaluate_parameters(context,authority._Node__parameters):
        if isinstance(item,dict):values.update(item)
    assert values['mode']==expected
