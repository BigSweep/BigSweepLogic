#!/usr/bin/env python3
"""Bounded live D455/URDF/EKF/Nav2 bench check. Never starts motor nodes.

Runs on private domain 90, with a stationary odom reference and no lidar input.
It tests only the depth costmap layer; physical obstacle/turn checks remain manual.
"""
import argparse
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

os.environ.update(ROS_DOMAIN_ID='90', ROS_LOCALHOST_ONLY='1', RMW_IMPLEMENTATION='rmw_cyclonedds_cpp')
os.environ.pop('CYCLONEDDS_URI', None)

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from geometry_msgs.msg import TransformStamped
from lifecycle_msgs.srv import ChangeState
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import CameraInfo, Image, Imu, PointCloud2
from sensor_msgs_py.point_cloud2 import read_points
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformListener
import yaml

ROOT = Path(__file__).resolve().parents[2]
CONFIG = ROOT / 'src/create_robot/create_driver/config'


def rotation(transform):
    q = transform.transform.rotation
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--seconds', type=float, default=60)
    args = parser.parse_args()
    directory = Path(__file__).parent / ('mounted_test_' + datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ'))
    directory.mkdir()
    processes, logs = [], []
    report = {'private_domain': 90, 'motor_driver_started': False,
              'stationary_odom_reference': True, 'lidar_layer_disabled_for_bench_check': True,
              'sample_seconds': args.seconds, 'output_directory': str(directory), 'passed': False}
    node = None
    try:
        # A second driver can destabilize USB streaming even on another ROS domain.
        for entry in Path('/proc').iterdir():
            if not entry.name.isdigit():
                continue
            try:
                command = (entry / 'cmdline').read_bytes().split(b'\0')
            except OSError:
                continue
            if command and command[0].endswith(b'/realsense2_camera_node'):
                raise RuntimeError('RealSense driver already running (PID ' + entry.name +
                                   '); stop robot/camera bringup before this bench test')
        def start(label, command):
            log = open(directory / (label + '.log'), 'w')
            logs.append(log)
            p = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            processes.append(p)
        def ros_node(package, executable, params, extra=()):
            path = directory / (executable + '.yaml')
            path.write_text(yaml.safe_dump(params))
            start(executable, ['ros2', 'run', package, executable, '--ros-args', '--params-file', str(path), *extra])
        start('camera', ['ros2', 'launch', 'generic_motor_driver', 'realsense_d455.launch.py',
                         'serial_no:=_039222250294', 'enable_pointcloud:=true', 'publish_mount_tf:=false'])
        urdf = subprocess.check_output(['xacro', str(ROOT / 'src/create_robot/create_description/urdf/rectangular_robot.urdf.xacro')], text=True)
        ros_node('robot_state_publisher', 'robot_state_publisher', {'robot_state_publisher': {'ros__parameters': {'robot_description': urdf}}})
        ekf = yaml.safe_load((CONFIG / 'ekf_d455.yaml').read_text())
        ekf['ekf_filter_node']['ros__parameters']['publish_tf'] = False
        ros_node('robot_localization', 'ekf_node', ekf, ('-r', '__node:=ekf_filter_node'))
        nav2 = yaml.safe_load((CONFIG / 'nav2_params.yaml').read_text())
        costmap = nav2['local_costmap']['local_costmap']['ros__parameters']
        costmap['d455_obstacle_layer']['enabled'] = True
        costmap['voxel_layer']['enabled'] = False
        ros_node('nav2_controller', 'controller_server', nav2)
        rclpy.init()
        node = rclpy.create_node('mounted_d455_bench_check')
        buffer = Buffer()
        listener = TransformListener(buffer, node)
        broadcaster = StaticTransformBroadcaster(node)
        reference = TransformStamped()
        reference.header.stamp = node.get_clock().now().to_msg()
        reference.header.frame_id = 'odom'
        reference.child_frame_id = 'base_footprint'
        reference.transform.rotation.w = 1.0
        broadcaster.sendTransform(reference)
        stats, gyros, accelerations, fused = {}, [], [], []
        latest = {'cloud': None, 'costmap': None}
        start_sample = [float('inf')]
        def observe(topic, message):
            now = time.monotonic()
            if now < start_sample[0]:
                return
            sample = stats.setdefault(topic, {'times': [], 'ages': [], 'stamps': set()})
            stamp = message.header.stamp.sec + message.header.stamp.nanosec / 1e9
            sample['times'].append(now)
            sample['ages'].append(node.get_clock().now().nanoseconds / 1e9 - stamp)
            sample['stamps'].add(stamp)
            sample['frame_id'] = message.header.frame_id
            if isinstance(message, Imu):
                gyros.append([message.angular_velocity.x, message.angular_velocity.y, message.angular_velocity.z])
                accelerations.append([message.linear_acceleration.x, message.linear_acceleration.y, message.linear_acceleration.z])
                sample['gyro_covariance'] = list(message.angular_velocity_covariance)
                sample['orientation_covariance'] = list(message.orientation_covariance)
            elif isinstance(message, PointCloud2):
                latest['cloud'] = message
                sample['points_last_frame'] = message.width * message.height
            elif isinstance(message, Image):
                sample.update(width=message.width, height=message.height, encoding=message.encoding)
            elif isinstance(message, CameraInfo):
                sample['intrinsics_valid'] = bool(message.k[0] > 0 and message.k[4] > 0)
        topics = {'/camera/d455/color/image_raw': Image, '/camera/d455/depth/image_rect_raw': Image,
                  '/camera/d455/color/camera_info': CameraInfo, '/camera/d455/depth/camera_info': CameraInfo,
                  '/camera/d455/imu': Imu, '/camera/d455/depth/color/points': PointCloud2}
        subscriptions = [node.create_subscription(typ, topic, lambda msg, topic=topic: observe(topic, msg), qos_profile_sensor_data)
                         for topic, typ in topics.items()]
        subscriptions.append(node.create_subscription(OccupancyGrid, '/local_costmap/costmap', lambda msg: latest.update(costmap=msg), 10))
        subscriptions.append(node.create_subscription(Odometry, '/odometry/filtered', lambda msg: fused.append(msg.twist.twist.angular.z) if time.monotonic() >= start_sample[0] else None, 10))
        def until(predicate, seconds):
            deadline = time.monotonic() + seconds
            while not predicate() and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.05)
            return predicate()
        client = node.create_client(ChangeState, '/controller_server/change_state')
        assert until(client.service_is_ready, 15), 'controller lifecycle service missing'
        for transition in (1, 3):
            req = ChangeState.Request()
            req.transition.id = transition
            future = client.call_async(req)
            assert until(future.done, 30) and future.result().success, 'controller configure/activate failed'
        assert until(lambda: buffer.can_transform('base_footprint', 'd455_imu_optical_frame', Time()) and buffer.can_transform('base_footprint', 'd455_depth_optical_frame', Time()), 20), 'camera calibrated TF unavailable'
        # Five seconds of stream warmup before the stationary sample.
        until(lambda: False, 5)
        start_sample[0] = time.monotonic()
        print('Sampling live camera/IMU for', args.seconds, 'seconds; keep stationary.', flush=True)
        until(lambda: False, args.seconds)
        report['topics'] = {}
        failures, reviews = [], []
        for topic in topics:
            if topic not in stats:
                failures.append('Missing topic: ' + topic)
                continue
            values = stats[topic]
            duration = values['times'][-1] - values['times'][0]
            rate = (len(values['times']) - 1) / duration if duration else 0
            report['topics'][topic] = {k: v for k, v in values.items() if k not in ('times', 'ages', 'stamps')}
            report['topics'][topic].update(count=len(values['times']), unique_timestamps=len(values['stamps']),
                                           received_hz=rate, age_p95_seconds=float(np.percentile(values['ages'], 95)))
            if rate < (100 if topic.endswith('/imu') else 8 if topic.endswith('/points') else 10):
                failures.append(topic + ': low rate')
            if np.percentile(values['ages'], 95) > .5:
                failures.append(topic + ': stale data')
            if values.get('intrinsics_valid') is False or values.get('points_last_frame', 1) == 0:
                failures.append(topic + ': invalid/empty data')
        report['transforms'] = {}
        for frame in ('d455_link', 'd455_depth_optical_frame', 'd455_imu_optical_frame'):
            tf = buffer.lookup_transform('base_footprint', frame, Time())
            t, q = tf.transform.translation, tf.transform.rotation
            report['transforms'][frame] = {'xyz': [t.x, t.y, t.z], 'quaternion_xyzw': [q.x, q.y, q.z, q.w]}
        assert np.allclose(report['transforms']['d455_link']['xyz'], [.09545, .0475, .325], atol=1e-6), 'mount TF differs from measured model'
        imu_rotation = rotation(buffer.lookup_transform('base_footprint', 'd455_imu_optical_frame', Time()))
        g = np.asarray(gyros) @ imu_rotation.T
        a = np.asarray(accelerations) @ imu_rotation.T
        report['stationary_imu'] = {
            'chassis_gyro_mean_rad_s': g.mean(axis=0).tolist(),
            'chassis_gyro_std_rad_s': g.std(axis=0).tolist(),
            'chassis_gyro_first_half_mean_rad_s': g[:len(g)//2].mean(axis=0).tolist(),
            'chassis_gyro_second_half_mean_rad_s': g[len(g)//2:].mean(axis=0).tolist(),
            'yaw_bias_equivalent_deg_per_minute': float(g[:, 2].mean() * 180 / math.pi * 60),
            'chassis_acceleration_mean_m_s2': a.mean(axis=0).tolist(),
            'mean_acceleration_norm_m_s2': float(np.linalg.norm(a, axis=1).mean()),
            'fused_odom_samples': len(fused),
            'fused_yaw_rate_mean_rad_s': float(np.mean(fused)) if fused else None,
            'motion_assessment': 'review if camera was moved; statistics assume stationary',
            'bias_correction_applied': False,
        }
        if not np.isfinite(g).all() or not np.isfinite(a).all():
            failures.append('Nonfinite IMU data')
        if not fused:
            failures.append('No EKF output from live IMU')
        if abs(g[:, 2].mean()) > .002:
            reviews.append('Stationary yaw bias exceeds 0.002 rad/s; review/calibrate before relying on gyro')
        if g.std(axis=0).max() > .01:
            reviews.append('Gyro variation suggests motion/vibration; repeat stationary sample')
        cloud, grid = latest['cloud'], latest['costmap']
        if cloud is None or grid is None:
            failures.append('No cloud or local costmap')
        else:
            raw = read_points(cloud, field_names=['x', 'y', 'z'], skip_nans=True)
            points = np.column_stack([raw[n] for n in ('x', 'y', 'z')])
            tf = buffer.lookup_transform('base_footprint', cloud.header.frame_id, Time())
            t = tf.transform.translation
            base = points @ rotation(tf).T + np.array([t.x, t.y, t.z])
            distance = np.linalg.norm(points, axis=1)
            keep = (distance >= .6) & (distance <= 3.) & (base[:,2] >= .08) & (base[:,2] <= 1.5)
            # Exclude the complete configured footprint from obstacle evidence.
            keep &= ~((base[:,0] >= -.24) & (base[:,0] <= 1.05) & (base[:,1] >= -.45) & (base[:,1] <= .35))
            candidates = base[keep]
            indices = np.floor((candidates[:,:2] - [grid.info.origin.position.x, grid.info.origin.position.y]) / grid.info.resolution).astype(int)
            valid = (indices[:,0]>=0) & (indices[:,0]<grid.info.width) & (indices[:,1]>=0) & (indices[:,1]<grid.info.height)
            indices = indices[valid]
            data = np.asarray(grid.data).reshape(grid.info.height, grid.info.width)
            hits = data[indices[:,1], indices[:,0]] if len(indices) else np.array([])
            report['depth_costmap'] = {'cloud_points': len(points), 'eligible_obstacle_points_in_map': len(indices),
                                       'eligible_points_on_lethal_cells': int(np.count_nonzero(hits >= 99)),
                                       'lethal_cells_total': int(np.count_nonzero(data >= 99)),
                                       'floor_alignment_physically_validated': False,
                                       'manual_obstacle_insert_remove_test_completed': False}
            if len(indices) and not np.any(hits >= 99):
                failures.append('Visible eligible cloud points not marked in costmap')
            if not len(indices):
                reviews.append('No eligible obstacle in camera view; place an obstacle for marking/clearing check')
        report['failures'], report['review_items'] = failures, reviews
        report['stream_tf_costmap_checks_passed'] = not failures
        report['stationary_bias_check_passed'] = bool(abs(g[:, 2].mean()) <= .002)
        report['passed'] = not failures and report['stationary_bias_check_passed']
    except Exception as exc:
        report['error'] = repr(exc)
        raise
    finally:
        if node is not None:
            node.destroy_node()
            rclpy.shutdown()
        for process in processes:
            try:
                os.killpg(process.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
        for process in processes:
            try:
                process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
        # A launch wrapper can exit before its children; reap its entire group.
        for process in processes:
            try:
                os.killpg(process.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
        for log in logs:
            log.close()
        camera_log = directory / 'camera.log'
        if camera_log.exists():
            report['camera_warnings'] = [line for line in camera_log.read_text(errors='replace').splitlines() if 'WARN' in line or 'ERROR' in line]
        (directory / 'report.json').write_text(json.dumps(report, indent=2) + '\n')
        print(json.dumps(report, indent=2), flush=True)
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
