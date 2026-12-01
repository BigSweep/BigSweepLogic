#!/usr/bin/env python3
"""Sample D455 ROS streams and report timestamps, sizes, and valid depth."""
import argparse
import json
import math
from pathlib import Path
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Imu, PointCloud2


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--seconds', type=float, default=15.0)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--no-imu', action='store_true')
    parser.add_argument('--pointcloud', action='store_true')
    parser.add_argument('--aligned', action='store_true')
    args = parser.parse_args()
    rclpy.init()
    node = Node('d455_stream_check')
    stats = {}
    subscriptions = []
    topics = {
        '/camera/d455/color/image_raw': Image,
        '/camera/d455/color/camera_info': CameraInfo,
        '/camera/d455/depth/image_rect_raw': Image,
        '/camera/d455/depth/camera_info': CameraInfo,
    }
    if args.pointcloud:
        topics['/camera/d455/depth/color/points'] = PointCloud2
    if args.aligned:
        topics['/camera/d455/aligned_depth_to_color/image_raw'] = Image
    if not args.no_imu:
        topics['/camera/d455/imu'] = Imu
    def callback(topic, message):
        now = time.monotonic()
        sample = stats.setdefault(topic, {'count': 0, 'unique_stamps': set(), 'first': now,
                                          'last': now, 'ages': []})
        sample['count'] += 1
        sample['last'] = now
        stamp = message.header.stamp.sec + message.header.stamp.nanosec / 1e9
        sample['unique_stamps'].add(stamp)
        sample['ages'].append(node.get_clock().now().nanoseconds / 1e9 - stamp)
        sample['frame_id'] = message.header.frame_id
        if isinstance(message, Image):
            sample.update(width=message.width, height=message.height, encoding=message.encoding)
            if message.encoding == '16UC1':
                image = np.ndarray((message.height, message.width), dtype='>u2' if message.is_bigendian else '<u2',
                                   buffer=message.data, strides=(message.step, 2))
                sample['nonzero_depth_fraction_last_frame'] = float(np.count_nonzero(image) / image.size)
        elif isinstance(message, PointCloud2):
            sample['points_last_frame'] = message.width * message.height
        elif isinstance(message, CameraInfo):
            sample['intrinsics_valid'] = bool(message.k[0] > 0 and message.k[4] > 0)
        elif isinstance(message, Imu):
            sample['angular_velocity_finite'] = all(math.isfinite(v) for v in (
                message.angular_velocity.x, message.angular_velocity.y, message.angular_velocity.z))
    for topic, message_type in topics.items():
        subscriptions.append(node.create_subscription(
            message_type, topic, lambda message, topic=topic: callback(topic, message), qos_profile_sensor_data))
    deadline = time.monotonic() + args.seconds
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    report = {'topics': {}, 'missing': sorted(set(topics) - set(stats)), 'unhealthy': []}
    for topic, sample in stats.items():
        result = {key: value for key, value in sample.items()
                  if key not in ('ages', 'unique_stamps', 'first', 'last')}
        result['unique_timestamps'] = len(sample['unique_stamps'])
        duration = sample['last'] - sample['first']
        result['received_hz'] = (sample['count'] - 1) / duration if duration > 0 else 0
        result['age_median_seconds'] = float(np.median(sample['ages']))
        result['age_p95_seconds'] = float(np.percentile(sample['ages'], 95))
        report['topics'][topic] = result
        minimum_rate = 50 if topic.endswith('/imu') else 5 if topic.endswith('/points') else 10
        if result['received_hz'] < minimum_rate:
            report['unhealthy'].append(f'{topic}: received rate below {minimum_rate} Hz')
        if result['age_p95_seconds'] > 0.5:
            report['unhealthy'].append(f'{topic}: p95 age exceeds 0.5 seconds')
        if result.get('intrinsics_valid') is False:
            report['unhealthy'].append(f'{topic}: invalid calibration intrinsics')
        if result.get('points_last_frame', 1) == 0 or result.get('nonzero_depth_fraction_last_frame', 1) == 0:
            report['unhealthy'].append(f'{topic}: empty depth/point cloud')
    text = json.dumps(report, indent=2)
    print(text)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(text + '\n')
    return 1 if report['missing'] or report['unhealthy'] else 0


if __name__ == '__main__':
    raise SystemExit(main())
