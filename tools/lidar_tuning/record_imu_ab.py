#!/usr/bin/env python3
"""Stationary D455 raw-IMU A/B acquisition, isolated from navigation ROS domains."""
import json
import os
from pathlib import Path
import signal
import sys
import subprocess
import time
from datetime import datetime, timezone

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan
from std_srvs.srv import Empty


ROOT = (Path(sys.argv[1]) if len(sys.argv) > 1 else
        Path('/home/user/test_ws/runs') / ('lidar-imu-ab_' + datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')))
ROOT.mkdir(parents=True, exist_ok=True)
processes = []
handles = []
state = {'status': 'starting', 'root': str(ROOT), 'test_seconds': 60,
         'pause_seconds': 90, 'domain_id': os.environ.get('ROS_DOMAIN_ID'),
         'normal_camera_configuration_changed': False, 'runs': []}
if len(sys.argv) > 1:
    previous = json.loads((ROOT / 'experiment.json').read_text())
    previous.setdefault('recovery_attempts', []).append({
        'previous_status': previous.get('status'), 'previous_error': previous.get('error'),
        'resumed_utc': datetime.now(timezone.utc).isoformat(),
        'camera_stream_restarted_between_states': True})
    state = previous
    state.pop('error', None)
    state['status'] = 'resuming'


def update(message):
    state['updated_utc'] = datetime.now(timezone.utc).isoformat()
    (ROOT / 'experiment.json').write_text(json.dumps(state, indent=2) + '\n')
    print(message, flush=True)


def launch(name, args):
    output = (ROOT / f'{name}.log').open('a')
    handles.append(output)
    p = subprocess.Popen(args, stdout=output, stderr=subprocess.STDOUT, start_new_session=True)
    processes.append(p)
    return p


def terminate(p):
    if p.poll() is None:
        os.killpg(p.pid, signal.SIGINT)
        try:
            p.wait(timeout=7)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)
            p.wait(timeout=3)


rclpy.init(args=[])
node = Node('lidar_imu_ab_experiment')
latest = {'accel': None, 'gyro': None, 'scan': None}
counts = {key: 0 for key in latest}


def received(key, msg):
    latest[key] = time.monotonic()
    counts[key] += 1


for name, topic, typ in [('accel', '/camera/d455/accel/sample', Imu),
                         ('gyro', '/camera/d455/gyro/sample', Imu), ('scan', '/scan', LaserScan)]:
    node.create_subscription(typ, topic, lambda msg, key=name: received(key, msg), qos_profile_sensor_data)
start_client = node.create_client(Empty, '/start_motor')
stop_client = node.create_client(Empty, '/stop_motor')


def spin(duration, require_imu=True, require_scan=False):
    deadline = time.monotonic() + duration
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.05)
        for p in processes[:2]:
            if p.poll() is not None:
                raise RuntimeError(f'Acquisition process exited: PID {p.pid}, code {p.returncode}')
        if require_imu:
            for key in ('accel', 'gyro'):
                if latest[key] is None or time.monotonic() - latest[key] > 1.5:
                    raise RuntimeError(f'IMU {key} missing or stalled')
        if require_scan and (latest['scan'] is None or time.monotonic() - latest['scan'] > 2):
            raise RuntimeError('LiDAR scans missing during on-state recording')


def motor(on):
    client = start_client if on else stop_client
    deadline = time.monotonic() + 12
    while not client.service_is_ready() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.1)
    if not client.service_is_ready():
        raise RuntimeError('LiDAR motor service unavailable')
    future = client.call_async(Empty.Request())
    deadline = time.monotonic() + 12
    while not future.done() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.05)
    if not future.done():
        raise RuntimeError('LiDAR motor service timed out')
    future.result()
    update('MOTOR ' + ('ON' if on else 'OFF') + ': service command completed')


try:
    update('Experiment directory: ' + str(ROOT))
    launch('camera', ['ros2', 'launch', 'realsense2_camera', 'rs_launch.py',
                     'camera_namespace:=camera', 'camera_name:=d455',
                     'serial_no:=_039222250294', 'enable_color:=false', 'enable_depth:=false',
                     'enable_infra1:=false', 'enable_infra2:=false',
                     'enable_gyro:=true', 'enable_accel:=true',
                     'gyro_fps:=400', 'accel_fps:=250', 'unite_imu_method:=0',
                     'pointcloud.enable:=false', 'align_depth.enable:=false',
                     'diagnostics_period:=1.0'])
    launch('lidar', ['/opt/ros/humble/lib/rplidar_ros/rplidar_node', '--ros-args',
                     '-p', 'serial_port:=/dev/lidar', '-p', 'serial_baudrate:=115200',
                     '-p', 'frame_id:=laser_frame', '-p', 'angle_compensate:=true',
                     '-p', 'auto_standby:=false'])
    deadline = time.monotonic() + 30
    while any(latest[k] is None for k in ('accel', 'gyro')) and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.1)
    if any(latest[k] is None for k in ('accel', 'gyro')):
        raise RuntimeError('D455 IMU topics did not start; inspect camera.log')
    motor(False)
    state['status'] = 'settling_off'
    update('LiDAR OFF: settling 15 seconds before baseline')
    spin(15)
    if latest['scan'] is not None and time.monotonic() - latest['scan'] < 3:
        raise RuntimeError('Scans continue after stop command: off-state not verified')
    for label in ('lidar_off', 'lidar_on'):
        if label == 'lidar_off' and (ROOT / label / 'measurement.json').exists():
            update('Preserving the completed 60-second off baseline')
            continue
        if label == 'lidar_on':
            state['status'] = 'pause'
            update('Off baseline complete; 90-second quiet pause before switching ON')
            spin(90)
            motor(True)
            deadline = time.monotonic() + 8
            while (latest['scan'] is None or time.monotonic() - latest['scan'] > 1) and time.monotonic() < deadline:
                spin(.1)
            if latest['scan'] is None or time.monotonic() - latest['scan'] > 1:
                raise RuntimeError('LiDAR did not produce fresh scans within startup grace period')
            state['status'] = 'settling_on'
            update('LiDAR ON: settling 10 seconds before recording')
            spin(10, require_scan=True)
        directory = ROOT / label
        directory.mkdir()
        record = launch(label + '_recorder', ['ros2', 'bag', 'record', '-o', str(directory / 'bag'),
                        '/camera/d455/accel/sample', '/camera/d455/gyro/sample',
                        '/camera/d455/accel/imu_info', '/camera/d455/gyro/imu_info',
                        '/tf_static', '/scan', '/rosout', '/diagnostics'])
        # Allow recorder discovery before counting the measurement window.
        spin(3, require_scan=label=='lidar_on')
        before = dict(counts)
        entry = {'state': label, 'started_unix_ns': time.time_ns(),
                 'measurement_duration_s': 60, 'directory': str(directory),
                 'motor_state_evidence': 'SDK start/stop command plus scan presence/absence; no independent tachometer'}
        state['runs'].append(entry)
        state['status'] = 'recording_' + label
        update('RECORDING ' + label + ': 60 seconds; do not touch the assembly')
        spin(60, require_scan=label=='lidar_on')
        entry['ended_unix_ns'] = time.time_ns()
        entry['received_during_window'] = {k: counts[k]-before[k] for k in counts}
        terminate(record)
        entry['recorder_exit_code'] = record.returncode
        if record.returncode:
            raise RuntimeError('Bag did not finalize cleanly')
        (directory / 'measurement.json').write_text(json.dumps(entry, indent=2)+'\n')
        update('Completed ' + label + ': ' + str(entry['received_during_window']))
    state['status'] = 'complete'
except BaseException as exc:
    state['status'] = 'incomplete'
    state['error'] = str(exc)
    update('Acquisition stopped: ' + str(exc))
    raise
finally:
    try:
        motor(False)
        state['final_motor_stop_command_completed'] = True
    except Exception as exc:
        state['final_motor_stop_error'] = str(exc)
    for p in reversed(processes):
        terminate(p)
    node.destroy_node()
    rclpy.try_shutdown()
    for stream in handles:
        stream.close()
    update('Final status: ' + state['status'])
