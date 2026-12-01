#!/usr/bin/env python3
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

"""Generate a bounded-rate XYZ obstacle cloud without altering native RGB-D images."""
import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from std_msgs.msg import Header


def depth_xyz(image, info, stride=2, minimum=.15, maximum=4.0):
    """Project nearest valid depth in each block using rectified camera calibration.

    Keep the pixel coordinates of each nearest return, preserving narrow depth
    obstacles better than dropping every other pixel. Native images are unchanged.
    ROS depth convention: 16UC1 millimeters, 32FC1 meters.
    """
    if stride < 1 or not 0 < minimum < maximum:
        raise ValueError('Invalid projection limits or stride')
    if image.width != info.width or image.height != info.height:
        raise ValueError('Depth image and camera calibration dimensions differ')
    if not image.header.frame_id or image.header.frame_id != info.header.frame_id:
        raise ValueError('Depth image and calibration optical frames differ')
    if image.encoding not in ('16UC1', '32FC1'):
        raise ValueError(f'Unsupported metric depth encoding: {image.encoding}')
    if info.roi.x_offset or info.roi.y_offset or info.binning_x > 1 or info.binning_y > 1:
        raise ValueError('ROI/binning must be reflected in a full-frame camera calibration')
    fx, fy, cx, cy = info.p[0], info.p[5], info.p[2], info.p[6]
    if not all(math.isfinite(x) for x in (fx, fy, cx, cy)) or fx <= 0 or fy <= 0:
        raise ValueError('Missing valid rectified projection intrinsics')
    dtype = np.dtype(('>' if image.is_bigendian else '<') + (
        'u2' if image.encoding == '16UC1' else 'f4'))
    if image.step < image.width * dtype.itemsize or len(image.data) < image.step * image.height:
        raise ValueError('Truncated depth image or invalid row stride')
    depth = np.ndarray((image.height, image.width), dtype=dtype, buffer=image.data,
                       strides=(image.step, dtype.itemsize)).astype(np.float32)
    if image.encoding == '16UC1':
        depth *= .001
    depth[~np.isfinite(depth) | (depth < minimum) | (depth > maximum)] = np.inf
    pad_y = (-image.height) % stride
    pad_x = (-image.width) % stride
    if pad_y or pad_x:
        depth = np.pad(depth, ((0, pad_y), (0, pad_x)), constant_values=np.inf)
    height, width = depth.shape[0] // stride, depth.shape[1] // stride
    blocks = depth.reshape(height, stride, width, stride).transpose(0, 2, 1, 3)
    blocks = blocks.reshape(height, width, stride * stride)
    nearest = blocks.argmin(axis=2)
    z = np.take_along_axis(blocks, nearest[..., None], axis=2)[..., 0]
    v, u = np.indices(z.shape)
    u = u * stride + nearest % stride
    v = v * stride + nearest // stride
    valid = np.isfinite(z)
    z = z[valid]
    return np.column_stack(((u[valid] - cx) * z / fx,
                            (v[valid] - cy) * z / fy, z)).astype('<f4')


class NavigationCloud(Node):
    """Only project new frames while an obstacle-cloud subscriber exists."""

    def __init__(self):
        super().__init__('d455_navigation_cloud')
        defaults = {'rate_hz': 5.0, 'stride': 2, 'min_depth_m': .15,
                    'max_depth_m': 4.0, 'max_receipt_age_s': .4}
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        self.config = {key: self.get_parameter(key).value for key in defaults}
        if self.config['rate_hz'] <= 0 or self.config['stride'] < 1:
            raise ValueError('rate_hz and stride must be positive')
        self.image = None
        self.info = None
        self.received = 0.0
        self.last_published = 0.0
        self.published = 0
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.publisher = self.create_publisher(PointCloud2, '/camera/d455/navigation/points', 1)
        self.create_subscription(Image, '/camera/d455/depth/image_rect_raw', self.on_image, qos)
        self.create_subscription(CameraInfo, '/camera/d455/depth/camera_info', self.on_info, qos)
        self.create_timer(1.0 / self.config['rate_hz'], self.publish_cloud)
        self.diagnostics = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        self.create_timer(1.0, self.publish_diagnostics)

    def on_image(self, image):
        self.image = image
        self.received = time.monotonic()

    def on_info(self, info):
        self.info = info

    def publish_cloud(self):
        if self.image is None or self.info is None or not self.publisher.get_subscription_count():
            return
        image, self.image = self.image, None
        if time.monotonic() - self.received > self.config['max_receipt_age_s']:
            self.get_logger().warning('Discarding stale navigation depth frame', throttle_duration_sec=5.)
            return
        try:
            xyz = depth_xyz(image, self.info, self.config['stride'],
                            self.config['min_depth_m'], self.config['max_depth_m'])
        except ValueError as exc:
            self.get_logger().error(str(exc), throttle_duration_sec=5.)
            return
        fields = [PointField(name=name, offset=i * 4, datatype=PointField.FLOAT32, count=1)
                  for i, name in enumerate(('x', 'y', 'z'))]
        cloud = PointCloud2(header=image.header, height=1, width=len(xyz), fields=fields,
                            is_bigendian=False, point_step=12, row_step=len(xyz) * 12,
                            data=xyz.tobytes(), is_dense=True)
        self.publisher.publish(cloud)
        self.last_published = time.monotonic()
        self.published += 1

    def publish_diagnostics(self):
        demanded = self.publisher.get_subscription_count() > 0
        age = time.monotonic() - self.last_published if self.last_published else None
        stale = demanded and (age is None or age > .5)
        status = DiagnosticStatus(
            name='d455_navigation_cloud', hardware_id='D455 depth',
            level=b'\x01' if stale else b'\x00',
            message=('Navigation cloud is stale or waiting for calibration' if stale
                     else 'Depth navigation active' if demanded else 'Idle: no cloud subscriber'),
            values=[KeyValue(key='published_total', value=str(self.published)),
                    KeyValue(key='seconds_since_cloud', value=str(age)),
                    KeyValue(key='target_hz', value=str(self.config['rate_hz']))])
        self.diagnostics.publish(DiagnosticArray(
            header=Header(
                stamp=self.get_clock().now().to_msg()), status=[status]))


def main():
    rclpy.init()
    node = NavigationCloud()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
