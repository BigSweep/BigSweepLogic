# Copyright 2026 jjhollad
# SPDX-License-Identifier: Apache-2.0
"""Stationary gravity-based D455 leveling, independent of drive controls."""

from collections import deque
import math
from pathlib import Path


IMU_TOPIC = '/camera/d455/imu'
CAMERA_ARGUMENTS = (
    'launch', 'generic_motor_driver', 'realsense_d455.launch.py',
    'serial_no:=_039222250294', 'enable_imu:=true', 'enable_rgbd:=false',
    'enable_pointcloud:=false', 'enable_navigation_cloud:=false',
    'publish_mount_tf:=false',
)


def camera_in_use(node):
    """Check ROS and local drivers, including a driver still starting up."""
    if node.get_publishers_info_by_topic(IMU_TOPIC):
        return f'Observing existing {IMU_TOPIC}'
    if ('d455', '/camera') in node.get_node_names_and_namespaces():
        return 'D455 driver detected. Waiting for its IMU stream.'
    for proc in Path('/proc').iterdir():
        if not proc.name.isdigit():
            continue
        try:
            argv = (proc / 'cmdline').read_bytes().split(b'\0')
        except OSError:
            continue
        if any(Path(a.decode(errors='replace')).name == 'realsense2_camera_node'
               for a in argv if a):
            return 'RealSense driver detected. Check IMU settings and ROS domain.'
    return None


class LevelEstimate:
    """Average fresh optical-frame acceleration without inventing an IMU zero."""

    def __init__(self):
        self.samples = deque()
        self.last_stamp = None
        self.last_receipt = None
        self.error = 'Waiting for camera IMU'

    def reject(self, reason):
        self.samples.clear()
        self.error = reason

    def add(self, acceleration, gyro, stamp, ros_now, receipt, frame):
        """Validate timing/frame/data before adding a stationary sample."""
        if frame != 'd455_imu_optical_frame':
            self.reject('Unexpected IMU frame: ' + frame)
            return
        if not all(math.isfinite(v) for v in (*acceleration, *gyro, stamp, ros_now, receipt)):
            self.reject('Invalid IMU data')
            return
        if stamp <= 0 or not -.02 <= ros_now - stamp <= .5:
            self.reject('IMU timestamp is stale or in the future')
            return
        if self.last_stamp is not None and stamp <= self.last_stamp:
            self.reject('IMU clock changed or repeated; waiting for fresh samples')
            # Reacquire after a camera clock reset, without accepting this sample.
            self.last_stamp = stamp
            return
        self.last_stamp = stamp
        self.last_receipt = receipt
        magnitude = math.sqrt(sum(v * v for v in acceleration))
        if not 5 <= magnitude <= 15:
            self.reject('Acceleration is unsuitable for a gravity estimate')
            return
        # Advisory motion rejection for the level display, not a drive safety gate.
        if math.sqrt(sum(v * v for v in gyro)) > .05:
            self.reject('Hold the camera still')
            return
        if self.samples and receipt - self.samples[-1][0] > .5:
            self.samples.clear()
        self.samples.append((receipt, acceleration))
        while self.samples and receipt - self.samples[0][0] > 1.5:
            self.samples.popleft()
        self.error = None

    def snapshot(self, receipt_now):
        """Return signed axes and total inclination, or an explicit invalid state."""
        if self.last_receipt is None or receipt_now - self.last_receipt > .5:
            return {'valid': False, 'status': 'Waiting for fresh camera IMU'}
        if self.error or not self.samples:
            return {'valid': False, 'status': self.error or 'Waiting for camera IMU'}
        if self.samples[-1][0] - self.samples[0][0] < .3:
            return {'valid': False, 'status': 'Hold still — averaging gravity'}
        mean = [sum(a[i] for _, a in self.samples) / len(self.samples) for i in range(3)]
        spread = math.sqrt(sum(sum((a[i] - mean[i]) ** 2 for i in range(3))
                               for _, a in self.samples) / len(self.samples))
        if spread > .2:
            return {'valid': False, 'status': 'Hold still — acceleration is changing'}
        x, y, z = mean
        if -y <= 0:
            return {'valid': False, 'status': 'Camera is inverted; point its top upward'}
        return {
            'valid': True, 'status': 'Live • 1.5-second gravity average',
            'forward_deg': math.degrees(math.atan2(-z, -y)),
            'side_deg': math.degrees(math.atan2(x, -y)),
            'total_deg': math.degrees(math.atan2(math.hypot(x, z), -y)),
            'age_s': receipt_now - self.last_receipt,
        }


def main():
    """Open the read-only level window, optionally owning a camera-only launch."""
    import argparse
    import os
    import signal
    import subprocess
    import sys

    import rclpy
    from PyQt5.QtCore import QTimer
    from PyQt5.QtWidgets import QApplication
    from robot_run_manager.camera_level_widget import CameraLevelWidget

    parser = argparse.ArgumentParser()
    parser.add_argument('--start-camera', action='store_true')
    args = parser.parse_args()
    rclpy.init(args=[])
    node = rclpy.create_node('camera_level_display')
    app = QApplication([sys.argv[0]])
    window = CameraLevelWidget(node)
    window.setWindowTitle('BigSweep — Live Camera Level')
    window.resize(760, 650)
    camera = None
    log = None

    def start_camera():
        nonlocal camera, log
        existing = camera_in_use(node)
        if existing:
            window.source_status.setText(existing)
            return
        logs = Path.home() / '.local/state/bigsweep'
        logs.mkdir(parents=True, exist_ok=True)
        log = (logs / 'live-camera-level.log').open('a')
        camera = subprocess.Popen(
            ['ros2', *CAMERA_ARGUMENTS], stdout=log, stderr=subprocess.STDOUT,
            start_new_session=True)
        window.source_status.setText('Camera-only session • close this window to stop its driver')

    def tick():
        rclpy.spin_once(node, timeout_sec=0)
        if camera is not None and camera.poll() is not None:
            window.source_status.setText('Camera driver stopped. See ~/.local/state/bigsweep/live-camera-level.log')

    timer = QTimer()
    timer.timeout.connect(tick)
    timer.start(5)
    if args.start_camera:
        QTimer.singleShot(1000, start_camera)
    signal.signal(signal.SIGINT, lambda *_: app.quit())
    signal.signal(signal.SIGTERM, lambda *_: app.quit())
    window.show()
    try:
        return app.exec_()
    finally:
        timer.stop()
        if camera is not None and camera.poll() is None:
            try:
                os.killpg(camera.pid, signal.SIGINT)
                camera.wait(timeout=6)
            except (ProcessLookupError, subprocess.TimeoutExpired):
                try:
                    os.killpg(camera.pid, signal.SIGTERM)
                    camera.wait(timeout=3)
                except (ProcessLookupError, subprocess.TimeoutExpired):
                    if camera.poll() is None:
                        os.killpg(camera.pid, signal.SIGKILL)
                        camera.wait(timeout=3)
        if log is not None:
            log.close()
        node.destroy_node()
        rclpy.shutdown()
