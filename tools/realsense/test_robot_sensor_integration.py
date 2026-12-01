#!/usr/bin/env python3
"""Exercise real Nav2/EKF nodes with synthetic sensors on isolated ROS domain 89.

No motor driver or camera is started. Requires sourced ROS/workspace environment.
"""
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

# Isolation is mandatory: never put synthetic sensor messages on the robot domain.
os.environ.update(ROS_DOMAIN_ID='89', ROS_LOCALHOST_ONLY='1', RMW_IMPLEMENTATION='rmw_cyclonedds_cpp')
os.environ.pop('CYCLONEDDS_URI', None)

import rclpy
from geometry_msgs.msg import TransformStamped
from lifecycle_msgs.srv import ChangeState
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from tf2_ros import StaticTransformBroadcaster
import yaml

ROOT = Path(__file__).resolve().parents[2]
CONFIG = ROOT / 'src/create_robot/create_driver/config'


def main():
    processes, logs = [], []
    report = {'synthetic_only': True, 'ros_domain_id': 89}
    with tempfile.TemporaryDirectory(prefix='d455_integration_') as directory:
        directory = Path(directory)
        def start(package, executable, parameters, extra=()):
            params = directory / (executable + '.yaml')
            params.write_text(yaml.safe_dump(parameters))
            log = open(directory / (executable + '.log'), 'w+')
            logs.append((executable, log))
            process = subprocess.Popen(['ros2', 'run', package, executable, '--ros-args',
                                        '--params-file', str(params), *extra],
                                       stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            processes.append(process)
        description = subprocess.check_output([
            'xacro', str(ROOT / 'src/create_robot/create_description/urdf/rectangular_robot.urdf.xacro'),
            'd455_nominal_extrinsics:=true'], text=True)
        start('robot_state_publisher', 'robot_state_publisher',
              {'robot_state_publisher': {'ros__parameters': {'robot_description': description}}})
        ekf = yaml.safe_load((CONFIG / 'ekf_d455.yaml').read_text())
        ekf['ekf_filter_node']['ros__parameters']['publish_tf'] = False
        start('robot_localization', 'ekf_node', ekf, ('-r', '__node:=ekf_filter_node'))
        nav2 = yaml.safe_load((CONFIG / 'nav2_params.yaml').read_text())
        nav2['local_costmap']['local_costmap']['ros__parameters']['d455_obstacle_layer']['enabled'] = True
        start('nav2_controller', 'controller_server', nav2)
        rclpy.init()
        node = rclpy.create_node('d455_synthetic_integration_check')
        broadcaster = StaticTransformBroadcaster(node)
        transform = TransformStamped()
        transform.header.stamp = node.get_clock().now().to_msg()
        transform.header.frame_id = 'odom'
        transform.child_frame_id = 'base_footprint'
        transform.transform.rotation.w = 1.0
        broadcaster.sendTransform(transform)
        imu_pub = node.create_publisher(Imu, '/camera/d455/imu', qos_profile_sensor_data)
        odom_pub = node.create_publisher(Odometry, '/wheel/odometry', 10)
        scan_pub = node.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        from sensor_msgs.msg import PointCloud2
        cloud_pub = node.create_publisher(PointCloud2, '/camera/d455/depth/color/points', qos_profile_sensor_data)
        samples, costs = [], []
        node.create_subscription(Odometry, '/odometry/filtered', lambda msg: samples.append(msg.twist.twist.angular.z), 10)
        node.create_subscription(OccupancyGrid, '/local_costmap/costmap', costs.append, 10)
        def publish():
            stamp = node.get_clock().now().to_msg()
            imu = Imu()
            imu.header = Header(stamp=stamp, frame_id='d455_imu_optical_frame')
            imu.orientation_covariance[0] = -1.0
            # Optical -Y maps to chassis +Z: proves TF rotation, not a topic rename.
            imu.angular_velocity.y = -0.2
            imu.angular_velocity_covariance = [0.01, 0., 0., 0., 0.01, 0., 0., 0., 0.01]
            imu_pub.publish(imu)
            odom = Odometry()
            odom.header = Header(stamp=stamp, frame_id='odom')
            odom.child_frame_id = 'base_footprint'
            odom.pose.pose.orientation.w = 1.0
            odom.twist.covariance[0] = odom.twist.covariance[7] = 0.01
            odom.twist.covariance[35] = 0.5
            odom_pub.publish(odom)
            scan = LaserScan()
            scan.header = Header(stamp=stamp, frame_id='laser_frame')
            scan.angle_min, scan.angle_max, scan.angle_increment = -3.14, 3.14, 0.01
            scan.range_min, scan.range_max = 0.1, 12.0
            scan.ranges = [3.0] * 629
            scan_pub.publish(scan)
            # Cluster at chassis (x=2m, z=0.2m), lower than horizontal lidar.
            points = [(0.0475 + dy, 0.125, 1.90455 + dx)
                      for dx in (-0.05, 0., 0.05) for dy in (-0.05, 0., 0.05)]
            cloud_pub.publish(create_cloud_xyz32(Header(stamp=stamp, frame_id='d455_depth_optical_frame'), points))
        node.create_timer(0.02, publish)
        def spin_until(predicate, seconds):
            deadline = time.monotonic() + seconds
            while not predicate() and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.05)
            return predicate()
        try:
            client = node.create_client(ChangeState, '/controller_server/change_state')
            assert spin_until(lambda: client.service_is_ready(), 15), 'controller lifecycle service unavailable'
            for transition in (1, 3):  # configure, activate
                request = ChangeState.Request()
                request.transition.id = transition
                future = client.call_async(request)
                assert spin_until(future.done, 20), 'lifecycle timeout'
                assert future.result().success, 'lifecycle transition rejected'
            assert spin_until(lambda: len(samples) > 50 and len(costs) >= 4, 15), 'EKF or costmap did not publish'
            report['ekf_yaw_rate_rad_s'] = samples[-1]
            assert 0.05 < samples[-1] < 0.25, f'optical gyro rotation/fusion failed: {samples[-1]}'
            grid = costs[-1]
            x = int((2.0 - grid.info.origin.position.x) / grid.info.resolution)
            y = int((0.0 - grid.info.origin.position.y) / grid.info.resolution)
            marked = max(grid.data[(y+dy)*grid.info.width + x+dx]
                         for dx in (-1, 0, 1) for dy in (-1, 0, 1))
            report['low_obstacle_cost_percent'] = marked
            assert marked >= 99, f'camera obstacle absent from local costmap: {marked}'
            report['passed'] = True
        finally:
            node.destroy_node()
            rclpy.shutdown()
            for process in processes:
                if process.poll() is None:
                    os.killpg(process.pid, signal.SIGINT)
            for process in processes:
                try:
                    process.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
            for name, log in logs:
                log.seek(0)
                (Path(__file__).parent / ('integration_' + name + '.log')).write_text(log.read())
                log.close()
            (Path(__file__).parent / 'robot_sensor_integration_report.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
