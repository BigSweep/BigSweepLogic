#!/usr/bin/env python3
"""Standalone D455 bringup; robot mounting transform is opt-in and measured."""
import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, GroupAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.actions import Node


def _mount_transform(context):
    if LaunchConfiguration('publish_mount_tf').perform(context).lower() not in ('true', '1'):
        return []
    values = {}
    for name in ('x', 'y', 'z', 'roll', 'pitch', 'yaw'):
        value = LaunchConfiguration('mount_' + name).perform(context)
        try:
            parsed = float(value)
            if not math.isfinite(parsed):
                raise ValueError('Mount values must be finite')
            values[name] = str(parsed)
        except ValueError as exc:
            raise RuntimeError('Supply all six measured mount_* values when publish_mount_tf:=true') from exc
    arguments = []
    for name, value in values.items():
        arguments.extend(['--' + name, value])
    arguments.extend([
        '--frame-id', LaunchConfiguration('parent_frame').perform(context),
        '--child-frame-id', 'd455_link',
    ])
    return [Node(package='tf2_ros', executable='static_transform_publisher',
                 name='d455_mount_transform', arguments=arguments, output='screen')]


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument('serial_no', default_value="''"),
        DeclareLaunchArgument('depth_profile', default_value='640,480,15'),
        DeclareLaunchArgument('color_profile', default_value='640,480,15'),
        DeclareLaunchArgument('enable_imu', default_value='true'),
        DeclareLaunchArgument('enable_pointcloud', default_value='false'),
        DeclareLaunchArgument('enable_rgbd', default_value='false'),
        DeclareLaunchArgument('enable_navigation_cloud', default_value='false'),
        DeclareLaunchArgument('navigation_cloud_rate', default_value='5.0'),
        DeclareLaunchArgument('navigation_cloud_stride', default_value='2'),
        DeclareLaunchArgument('align_depth', default_value='false'),
        DeclareLaunchArgument('publish_mount_tf', default_value='false'),
        DeclareLaunchArgument('parent_frame', default_value='base_footprint'),
    ]
    arguments.extend(DeclareLaunchArgument('mount_' + name, default_value='')
                     for name in ('x', 'y', 'z', 'roll', 'pitch', 'yaw'))
    return LaunchDescription(arguments + [OpaqueFunction(function=_mount_transform),
                                          OpaqueFunction(function=_camera_launch)])


def _camera_launch(context):
    vendor_launch = Path(get_package_share_directory('realsense2_camera')) / 'launch' / 'rs_launch.py'
    bindings = {
            'camera_namespace': 'camera',
            'camera_name': 'd455',
            'serial_no': LaunchConfiguration('serial_no'),
            'enable_color': LaunchConfiguration('enable_rgbd'),
            'enable_depth': 'true',
            'enable_infra1': 'false',
            'enable_infra2': 'false',
            'rgb_camera.color_profile': LaunchConfiguration('color_profile'),
            'depth_module.depth_profile': LaunchConfiguration('depth_profile'),
            'enable_gyro': LaunchConfiguration('enable_imu'),
            'enable_accel': LaunchConfiguration('enable_imu'),
            'unite_imu_method': '2',
            'pointcloud.enable': LaunchConfiguration('enable_pointcloud'),
            'enable_sync': LaunchConfiguration('enable_rgbd'),
            'pointcloud.allow_no_texture_points': 'true',
            'decimation_filter.enable': 'false',
            'decimation_filter.filter_magnitude': '2',
            'align_depth.enable': LaunchConfiguration('align_depth'),
            'publish_tf': 'true',
            'diagnostics_period': '1.0',
            'wait_for_device_timeout': '15.0',
        }
    # Resolve wrapper arguments before isolating the upstream launch context.
    # Otherwise upstream treats our mount/profile aliases as unsupported params.
    bindings = {name: value.perform(context) if isinstance(value, LaunchConfiguration) else value
                for name, value in bindings.items()}
    camera = IncludeLaunchDescription(PythonLaunchDescriptionSource(str(vendor_launch)),
                                      launch_arguments=bindings.items())
    navigation_cloud = Node(
        package='generic_motor_driver', executable='d455_navigation_cloud.py',
        name='d455_navigation_cloud', output='screen',
        condition=IfCondition(LaunchConfiguration('enable_navigation_cloud')),
        parameters=[{
            'rate_hz': ParameterValue(LaunchConfiguration('navigation_cloud_rate'), value_type=float),
            'stride': ParameterValue(LaunchConfiguration('navigation_cloud_stride'), value_type=int),
        }],
    )
    return [GroupAction(scoped=True, forwarding=False, actions=[camera]), navigation_cloud]
