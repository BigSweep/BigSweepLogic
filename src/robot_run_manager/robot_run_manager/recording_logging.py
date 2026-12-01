# Copyright 2026 jjhollad
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Low-volume, independent recording evidence; never changes robot log levels."""
import json
import math
from pathlib import Path
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rcl_interfaces.msg import Log
from diagnostic_msgs.msg import DiagnosticArray
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

from robot_run_manager.hardware_telemetry import (
    HARDWARE_TOPIC, INVENTORY_TOPIC, HardwareCollector,
)


HEALTH_TOPIC = '/recording/health'


RGBD_TOPICS = (
    '/camera/d455/color/image_raw', '/camera/d455/color/camera_info',
    '/camera/d455/depth/image_rect_raw', '/camera/d455/depth/camera_info',
    '/camera/d455/color/metadata', '/camera/d455/depth/metadata',
)


def recording_topics(topics, lightweight=True, rgbd=False):
    """Capture native RGB-D on demand; reconstruct aligned images/clouds offline."""
    visualization = (
        '/trajectories', '/particle_cloud',
        '/local_costmap/costmap', '/global_costmap/costmap',
        '/controller_server/FollowPath/trajectory_cloud',
        '/controller_server/FollowPath/cost_cloud',
    )
    camera_images = ('/camera/d455/color/', '/camera/d455/depth/',
                     '/camera/d455/aligned_depth_to_color/', '/camera/d455/navigation/')
    selected = [topic for topic in topics if not topic.startswith(camera_images)
                and not (lightweight and topic.startswith(visualization))]
    if rgbd:
        selected.extend(topic for topic in RGBD_TOPICS if topic not in selected)
    return selected


def write_qos(directory):
    """Accept both reliable and best-effort publishers without durability conflicts."""
    path = Path(directory) / 'recording_qos.yaml'
    path.write_text(''.join(
        f'{topic}:\n  history: keep_last\n  depth: 10000\n'
        '  reliability: best_effort\n  durability: volatile\n'
        for topic in ('/rosout', '/diagnostics', '/diagnostics_agg', HEALTH_TOPIC)
    ) + (f'{HARDWARE_TOPIC}:\n  history: keep_last\n  depth: 10\n'
         '  reliability: best_effort\n  durability: volatile\n') + (f'{INVENTORY_TOPIC}:\n  history: keep_last\n  depth: 1\n'
         '  reliability: reliable\n  durability: transient_local\n'), encoding='utf-8')
    return path


def level_number(value):
    return int.from_bytes(value, 'little') if isinstance(value, bytes) else int(value)


def scan_counts(message):
    """Separate absent returns from finite values outside the declared limits."""
    counts = {'slots': len(message.ranges), 'valid': 0, 'no_return': 0,
              'nan': 0, 'below_min': 0, 'above_max': 0, 'negative_inf': 0}
    for value in message.ranges:
        if math.isnan(value):
            key = 'nan'
        elif math.isinf(value):
            key = 'no_return' if value > 0 else 'negative_inf'
        elif value < message.range_min:
            key = 'below_min'
        elif value > message.range_max:
            key = 'above_max'
        else:
            key = 'valid'
        counts[key] += 1
    return counts


class RecordingObserver(Node):
    """Preserve received logs and one-second sensor/TF summaries beside the bag."""

    def __init__(self, directory):
        super().__init__('recording_observer')
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=True)
        self.streams = {name: (self.directory / f'{name}.jsonl').open(
            'a', encoding='utf-8', buffering=1)
            for name in ('rosout', 'diagnostics', 'health', 'publishers')}
        self.received = {'rosout': 0, 'diagnostics': 0, 'scan': 0, 'tf': 0}
        self.scan_window = {}
        self.last_scan_stamp = None
        self.last_scan_received = None
        self.scan_age = None
        self.tf_stamps = {}
        self.last_graph = None
        self.failures = set()
        self.hardware = HardwareCollector(self.directory)
        self.hardware.start()
        self.last_hardware_sample = None
        self.inventory_published = False
        qos = QoSProfile(depth=10000, reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
        self.create_subscription(Log, '/rosout', self.on_log, qos)
        self.create_subscription(DiagnosticArray, '/diagnostics', self.on_diagnostics, qos)
        self.create_subscription(DiagnosticArray, '/diagnostics_agg', self.on_diagnostics, qos)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos)
        self.create_subscription(TFMessage, '/tf', self.on_tf, qos)
        self.publisher = self.create_publisher(String, HEALTH_TOPIC, 10)
        self.hardware_publisher = self.create_publisher(String, HARDWARE_TOPIC, 2)
        self.inventory_publisher = self.create_publisher(
            String, INVENTORY_TOPIC, QoSProfile(
                depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(1.0, self.health)
        self.create_timer(5.0, self.graph)
        self.create_timer(.2, self.resources)
        self.emit('health', {'event': 'observer_started', 'clock': 'system',
                            'capture_policy': 'all received rosout severities; diagnostic WARN+'})

    def emit(self, stream, record):
        record = {'received_unix_ns': time.time_ns(), **record}
        try:
            self.streams[stream].write(json.dumps(record, allow_nan=False) + '\n')
        except (OSError, ValueError) as exc:
            if stream not in self.failures:
                self.failures.add(stream)
                print(f'Cannot write {stream} evidence: {exc}', file=sys.stderr, flush=True)

    def on_log(self, msg):
        self.received['rosout'] += 1
        self.emit('rosout', {'stamp_ns': msg.stamp.sec * 10**9 + msg.stamp.nanosec,
                            'level': level_number(msg.level), 'node': msg.name,
                            'message': msg.msg, 'file': msg.file,
                            'function': msg.function, 'line': msg.line})

    def on_diagnostics(self, msg):
        self.received['diagnostics'] += 1
        for status in msg.status:
            if level_number(status.level) >= 1:
                self.emit('diagnostics', {
                    'stamp_ns': msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec,
                    'level': level_number(status.level), 'name': status.name,
                    'hardware_id': status.hardware_id, 'message': status.message,
                    'values': [{'key': v.key, 'value': v.value} for v in status.values]})

    def on_scan(self, msg):
        self.received['scan'] += 1
        now = time.time()
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        for key, value in scan_counts(msg).items():
            self.scan_window[key] = self.scan_window.get(key, 0) + value
        self.scan_window['messages'] = self.scan_window.get('messages', 0) + 1
        if self.last_scan_stamp is not None:
            delta = stamp - self.last_scan_stamp
            self.scan_window['max_header_gap_s'] = max(
                self.scan_window.get('max_header_gap_s', 0), delta)
            if delta > .2 or delta <= 0:
                self.emit('health', {'event': 'scan_gap_or_clock_jump',
                                    'header_delta_s': delta, 'frame': msg.header.frame_id})
        self.scan_age = now - stamp
        self.last_scan_stamp = stamp
        self.last_scan_received = now

    def on_tf(self, msg):
        self.received['tf'] += 1
        for transform in msg.transforms:
            self.tf_stamps[f'{transform.header.frame_id}->{transform.child_frame_id}'] = (
                transform.header.stamp.sec + transform.header.stamp.nanosec * 1e-9)

    def health(self):
        now = time.time()
        record = {'event': 'health', 'total_received': dict(self.received),
                  'scan_window': self.scan_window,
                  'last_scan_header_age_at_receipt_s': self.scan_age,
                  'seconds_since_scan_receipt': (
                      None if self.last_scan_received is None else now - self.last_scan_received),
                  'tf_latest_header_age_s': {k: now - v for k, v in self.tf_stamps.items()},
                  'sidecar_write_failures': sorted(self.failures),
                  'hardware_sample_age_s': ((time.time_ns() - self.hardware.latest['sample_unix_ns']) / 1e9
                                            if self.hardware.latest else None),
                  'hardware_sidecar_write_error': self.hardware.write_error}
        self.emit('health', record)
        self.publisher.publish(String(data=json.dumps(record)))
        self.scan_window = {}

    def graph(self):
        endpoints = {}
        for topic in ('/rosout', '/scan', '/tf', '/diagnostics', '/diagnostics_agg'):
            endpoints[topic] = [
                {'node': f'{info.node_namespace.rstrip("/")}/{info.node_name}',
                 'reliability': str(info.qos_profile.reliability),
                 'durability': str(info.qos_profile.durability)}
                for info in self.get_publishers_info_by_topic(topic)]
        encoded = json.dumps(endpoints, sort_keys=True)
        if encoded != self.last_graph:
            self.emit('publishers', {'publishers': endpoints})
            self.last_graph = encoded

    def resources(self):
        # No filesystem scanning, subprocesses, or waits in the ROS callback.
        if self.hardware.inventory_record and not self.inventory_published:
            self.inventory_publisher.publish(String(data=json.dumps(self.hardware.inventory_record)))
            self.inventory_published = True
        record = self.hardware.latest
        if record is not None and record.get('sample_unix_ns') != self.last_hardware_sample:
            payload = {**record, 'published_unix_ns': time.time_ns(),
                       'published_ros_time_ns': self.get_clock().now().nanoseconds}
            self.hardware_publisher.publish(String(data=json.dumps(payload, allow_nan=False)))
            self.last_hardware_sample = record.get('sample_unix_ns')

    def close_logs(self):
        self.hardware.close()
        self.emit('health', {'event': 'observer_stopped', 'total_received': self.received})
        for stream in self.streams.values():
            stream.close()


def main():
    rclpy.init(args=[])
    observer = RecordingObserver(sys.argv[1])
    try:
        rclpy.spin(observer)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        observer.close_logs()
        observer.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
