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

"""Run a distance-terminated straight-line calibration command."""

import argparse
import math
from typing import Iterable, Optional

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node


class LinearCalibration(Node):
    """Publish forward velocity until odometry reaches a target distance."""

    def __init__(
        self,
        linear_speed: float,
        duration: float,
        topic: str,
        target_distance: float,
        odom_topic: str,
        preroll: float,
    ):
        super().__init__('linear_calibration')
        self.linear_speed = linear_speed
        self.max_duration = duration
        self.target_distance = target_distance
        self.publisher = self.create_publisher(Twist, topic, 10)
        self.create_subscription(Odometry, odom_topic, self.odom_callback, 10)
        self.preroll = preroll
        self.ready_time = None
        self.start_time = None
        self.start_pose = None
        self.previous_pose = None
        self.distance = 0.0
        self.done = False
        self.latest_odom = None
        self.state = 'waiting'
        self.timer = self.create_timer(0.05, self.update)
        self.get_logger().info(
            'Linear calibration: command linear.x='
            f'{linear_speed:.4f} m/s until {target_distance:.4f} m on '
            f'{odom_topic}; timeout={duration:.3f}s'
        )

    def odom_callback(self, message: Odometry):
        pose = message.pose.pose.position
        self.latest_odom = (pose.x, pose.y)
        if self.state != 'driving' or self.previous_pose is None:
            return
        travelled = math.hypot(
            pose.x - self.previous_pose[0],
            pose.y - self.previous_pose[1],
        )
        self.distance += travelled
        self.previous_pose = (pose.x, pose.y)

    def update(self):
        now = self.get_clock().now()
        msg = Twist()

        if self.state == 'waiting':
            self.publisher.publish(msg)
            if self.publisher.get_subscription_count() == 0:
                return
            if self.latest_odom is None:
                return
            if self.ready_time is None:
                self.ready_time = now
                self.get_logger().info(
                    'Linear calibration ready: cmd_vel subscriber and odom '
                    'received; holding zero before motion.'
                )
                return
            ready_elapsed = (now - self.ready_time).nanoseconds / 1e9
            if ready_elapsed < self.preroll:
                return
            self.state = 'driving'
            self.start_time = now
            self.start_pose = self.latest_odom
            self.previous_pose = self.latest_odom
            self.distance = 0.0
            self.get_logger().info(
                'Linear calibration command start: '
                f'target_distance={self.target_distance:.4f} m '
                f'linear.x={self.linear_speed:.4f} m/s'
            )

        if self.state == 'driving':
            elapsed = (now - self.start_time).nanoseconds / 1e9
            if self.distance >= self.target_distance:
                self.finish('target distance reached', elapsed)
                return
            if elapsed >= self.max_duration:
                self.finish('timeout before target distance', elapsed)
                return
            msg.linear.x = self.linear_speed
            self.publisher.publish(msg)
            return

        self.publisher.publish(msg)

    def finish(self, reason: str, elapsed: float):
        self.publisher.publish(Twist())
        self.state = 'stopping'
        if not self.done:
            self.done = True
            self.get_logger().info(
                'Linear calibration complete: '
                f'{reason}; commanded_time={elapsed:.4f}s '
                f'odom_distance={self.distance:.4f} m '
                f'target_distance={self.target_distance:.4f} m'
            )
            self.create_timer(0.5, self.shutdown)

    @staticmethod
    def shutdown():
        rclpy.shutdown()


def parse_args(argv: Optional[Iterable[str]] = None):
    parser = argparse.ArgumentParser(
        description='Command straight-line motion for linear calibration.',
    )
    parser.add_argument(
        '--linear-speed',
        type=float,
        default=0.2,
        help='Forward velocity in m/s. Default: 0.2.',
    )
    parser.add_argument(
        '--duration',
        type=float,
        default=20.0,
        help='Maximum drive duration in seconds. Default: 20.0.',
    )
    parser.add_argument(
        '--target-distance',
        type=float,
        default=2.0,
        help='Odometry distance target in metres. Default: 2.0.',
    )
    parser.add_argument(
        '--topic',
        default='/cmd_vel_calibration',
        help='Twist command topic. Default: /cmd_vel.',
    )
    parser.add_argument(
        '--odom-topic',
        default='/odom',
        help='Odometry topic used to terminate the test. Default: /odom.',
    )
    parser.add_argument(
        '--preroll',
        type=float,
        default=1.0,
        help='Zero-command settling time after discovery, in seconds.',
    )
    return parser.parse_args(argv)


def main(argv: Optional[Iterable[str]] = None) -> int:
    args = parse_args(argv)
    rclpy.init(args=None)
    node = LinearCalibration(
        args.linear_speed,
        args.duration,
        args.topic,
        args.target_distance,
        args.odom_topic,
        args.preroll,
    )
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publisher.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
