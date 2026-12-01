"""Process-isolated ROS integration: synthetic sensors and private command topics."""
import os
from pathlib import Path
import subprocess
import sys
import signal
import time

import pytest


def test_synthetic_graph_stop_reset_and_rearm():
    env = dict(os.environ, ROS_DOMAIN_ID='97', ROS_LOCALHOST_ONLY='1',
               PYTHONDONTWRITEBYTECODE='1')
    env.pop('CYCLONEDDS_URI', None)
    result = subprocess.run([sys.executable, '-B', str(Path(__file__).resolve())],
                            env=env, capture_output=True, text=True, timeout=25)
    assert result.returncode == 0, result.stdout + result.stderr


def smoke():
    import math
    import time
    import numpy as np
    import rclpy
    from geometry_msgs.msg import TransformStamped, Twist
    from nav_msgs.msg import Odometry
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Bool
    from std_srvs.srv import SetBool, Trigger
    from tf2_ros import StaticTransformBroadcaster
    from sweeper_geometry.ros_nodes import GeometryNavigator, VelocitySafety

    rclpy.init()
    navigator, gate, probe = GeometryNavigator(), VelocitySafety(), Node('geometry_test_probe')
    executor = SingleThreadedExecutor()
    for node in (navigator, gate, probe):
        executor.add_node(node)
    received = []
    probe.create_subscription(
        Twist, '/geometry/checked_cmd_vel',
        lambda msg: received.append((msg.linear.x, msg.angular.z)), 10)
    scan_pub = probe.create_publisher(LaserScan, '/scan', 1)
    odom_pub = probe.create_publisher(Odometry, '/odom', 1)
    estop_pub = probe.create_publisher(Bool, '/velocity_safety/emergency_stop', 1)
    broadcaster = StaticTransformBroadcaster(probe)
    transform = TransformStamped()
    transform.header.frame_id = 'base_footprint'
    transform.child_frame_id = 'laser_frame'
    transform.transform.translation.z = .35
    transform.transform.rotation.w = 1.
    broadcaster.sendTransform(transform)
    angles = np.linspace(-math.pi, math.pi, 721)
    c, s = np.cos(angles), np.sin(angles)
    with np.errstate(divide='ignore', invalid='ignore'):
        ranges = np.minimum(np.where(c > 0, 8. / c, -5. / c),
                            np.where(s > 0, 2. / s, -2. / s)).tolist()

    def spin(seconds, sensors=True):
        deadline, next_sample = time.monotonic() + seconds, 0.
        while time.monotonic() < deadline:
            if sensors and time.monotonic() >= next_sample:
                stamp = probe.get_clock().now().to_msg()
                scan = LaserScan(angle_min=-math.pi, angle_increment=math.pi / 360,
                                 range_min=.05, range_max=20., ranges=ranges)
                scan.header.frame_id, scan.header.stamp = 'laser_frame', stamp
                odom = Odometry()
                odom.header.frame_id, odom.child_frame_id = 'odom', 'base_footprint'
                odom.header.stamp = stamp
                odom.pose.pose.orientation.w = 1.
                scan_pub.publish(scan)
                odom_pub.publish(odom)
                next_sample = time.monotonic() + .05
            executor.spin_once(timeout_sec=.002)

    def call(kind, path, request, expected=True):
        client = probe.create_client(kind, path)
        future = client.call_async(request)
        deadline = time.monotonic() + 2.
        while not future.done() and time.monotonic() < deadline:
            spin(.05)
        assert future.done(), path
        result = future.result()
        probe.destroy_client(client)
        assert result.success is expected, result.message

    try:
        spin(1.0)
        assert received and all(v == w == 0 for v, w in received)
        assert gate.healthy() and navigator.healthy()
        call(SetBool, '/velocity_safety/set_enabled', SetBool.Request(data=True))
        received.clear()
        spin(.4)
        assert any(v > 0 for v, w in received), gate.gate.reason
        spin(.5, sensors=False)
        received.clear()
        spin(.1, sensors=False)
        assert gate.gate.latched
        assert received and all(v == w == 0 for v, w in received)
        received.clear()
        spin(.4)
        assert received and all(v == w == 0 for v, w in received)
        call(Trigger, '/velocity_safety/reset', Trigger.Request())
        call(SetBool, '/velocity_safety/set_enabled', SetBool.Request(data=True))
        received.clear()
        spin(.3)
        assert any(v > 0 for v, w in received)
        estop_pub.publish(Bool(data=True))
        spin(.2)
        call(Trigger, '/velocity_safety/reset', Trigger.Request(), expected=False)
        estop_pub.publish(Bool(data=False))
        received.clear()
        spin(.2)
        assert gate.gate.latched
        assert received and all(v == w == 0 for v, w in received)
        print('Synthetic graph: disarm, motion, stale sensor stop, no replay, reset/rearm and estop passed')
    finally:
        executor.shutdown()
        for node in (navigator, gate, probe):
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    smoke()


# Test real process entrypoints: SIGINT/SIGTERM both use bounded, idempotent
# cleanup. A separate domain and isolated output ensure no hardware path exists.
@pytest.mark.parametrize('entry', ['navigator_main', 'safety_main'])
@pytest.mark.parametrize('stop_signal', [signal.SIGINT, signal.SIGTERM])
def test_entrypoint_signal_cleanup(entry, stop_signal):
    env = dict(os.environ, ROS_DOMAIN_ID='98', ROS_LOCALHOST_ONLY='1',
               PYTHONDONTWRITEBYTECODE='1')
    env.pop('CYCLONEDDS_URI', None)
    process = subprocess.Popen(
        [sys.executable, '-B', '-c', f'from sweeper_geometry.ros_nodes import {entry}; {entry}()'],
        env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, start_new_session=True)
    try:
        time.sleep(1.)
        assert process.poll() is None
        for _ in range(3):
            if process.poll() is None:
                process.send_signal(stop_signal)
            time.sleep(.005)
        output, _ = process.communicate(timeout=5)
        assert process.returncode == 0, output
        assert 'Traceback' not in output
    finally:
        if process.poll() is None:
            process.kill()
            process.wait(timeout=5)
