"""Camera extrinsics must be explicitly supplied, never silently guessed."""
import importlib.util
from pathlib import Path

from launch import LaunchContext
import pytest


path = Path(__file__).parents[1] / 'launch/realsense_d455.launch.py'
spec = importlib.util.spec_from_file_location('d455_launch', path)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def test_camera_bench_mode_does_not_publish_robot_extrinsics():
    context = LaunchContext()
    context.launch_configurations['publish_mount_tf'] = 'false'
    assert module._mount_transform(context) == []


@pytest.mark.parametrize('invalid', ['', 'nan', 'inf'])
def test_mount_rejects_missing_or_invalid_measurements(invalid):
    context = LaunchContext()
    context.launch_configurations.update(publish_mount_tf='true', parent_frame='base_footprint')
    for name in ['x', 'y', 'z', 'roll', 'pitch', 'yaw']:
        context.launch_configurations['mount_' + name] = '0.0'
    context.launch_configurations['mount_z'] = invalid
    with pytest.raises(RuntimeError, match='measured'):
        module._mount_transform(context)


@pytest.mark.parametrize('capture,navigation', [('false', 'true'), ('true', 'false'), ('true', 'true')])
def test_native_images_are_preserved_and_dense_vendor_cloud_is_optional(capture, navigation):
    from launch.actions import DeclareLaunchArgument
    context = LaunchContext()
    context.launch_configurations.update(enable_rgbd=capture, enable_navigation_cloud=navigation)
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    group, cloud = module._camera_launch(context)
    # GroupAction adds scope-management entities; find the actual camera include.
    from launch.actions import IncludeLaunchDescription
    include = next(action for action in group.get_sub_entities() if isinstance(action, IncludeLaunchDescription))
    arguments = dict(include.launch_arguments)
    assert arguments['enable_color'] == capture
    assert arguments['enable_depth'] == 'true'
    assert arguments['depth_module.depth_profile'] == '640,480,15'
    assert arguments['rgb_camera.color_profile'] == '640,480,15'
    assert arguments['decimation_filter.enable'] == 'false'
    assert arguments['pointcloud.enable'] == 'false'
    assert arguments['align_depth.enable'] == 'false'
    assert arguments['enable_sync'] == capture
    assert cloud.condition.evaluate(context) is (navigation == 'true')
