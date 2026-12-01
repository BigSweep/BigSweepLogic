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

"""Run a yaw-terminated pure-spin angular calibration command."""

import argparse
import math
from typing import Iterable, Optional

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node


class AngularCalibration(Node):
    """Publish angular velocity until odometry reaches a target yaw change."""

    def __init__(
        self,
        angular_speed: float,
        duration: float,
        topic: str,
        target_yaw: float,
        odom_topic: str,
        preroll: float,
    ):
        super().__init__('angular_calibration')
        self.angular_speed = angular_speed
        self.max_duration = duration
        self.target_yaw = target_yaw
        self.publisher = self.create_publisher(Twist, topic, 10)
        self.create_subscription(Odometry, odom_topic, self.odom_callback, 10)
        self.preroll = preroll
        self.ready_time = None
        self.start_time = None
        self.previous_yaw = None
        self.yaw = 0.0
        self.done = False
        self.latest_yaw = None
        self.state = 'waiting'
        self.timer = self.create_timer(0.05, self.update)
        self.get_logger().info(
            'Angular calibration: command angular.z='
            f'{angular_speed:.4f} rad/s until {target_yaw:.4f} rad on '
            f'{odom_topic}; timeout={duration:.3f}s'
        )

    @staticmethod
    def yaw_from_quaternion(q):
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    @staticmethod
    def unwrap_delta(previous: float, current: float) -> float:
        return math.atan2(
            math.sin(current - previous),
            math.cos(current - previous),
        )

    def odom_callback(self, message: Odometry):
        current_yaw = self.yaw_from_quaternion(message.pose.pose.orientation)
        self.latest_yaw = current_yaw
        if self.state != 'driving' or self.previous_yaw is None:
            return
        self.yaw += self.unwrap_delta(self.previous_yaw, current_yaw)
        self.previous_yaw = current_yaw

    def update(self):
        now = self.get_clock().now()
        msg = Twist()

        if self.state == 'waiting':
            self.publisher.publish(msg)
            if self.publisher.get_subscription_count() == 0:
                return
            if self.latest_yaw is None:
                return
            if self.ready_time is None:
                self.ready_time = now
                self.get_logger().info(
                    'Angular calibration ready: cmd_vel subscriber and odom '
                    'received; holding zero before motion.'
                )
                return
            ready_elapsed = (now - self.ready_time).nanoseconds / 1e9
            if ready_elapsed < self.preroll:
                return
            self.state = 'driving'
            self.start_time = now
            self.previous_yaw = self.latest_yaw
            self.yaw = 0.0
            self.get_logger().info(
                'Angular calibration command start: '
                f'target_yaw={self.target_yaw:.4f} rad '
                f'angular.z={self.angular_speed:.4f} rad/s'
            )

        if self.state == 'driving':
            elapsed = (now - self.start_time).nanoseconds / 1e9
            target_reached = (
                self.yaw >= self.target_yaw
                if self.target_yaw >= 0.0
                else self.yaw <= self.target_yaw
            )
            if target_reached:
                self.finish('target yaw reached', elapsed)
                return
            if elapsed >= self.max_duration:
                self.finish('timeout before target yaw', elapsed)
                return
            msg.angular.z = self.angular_speed
            self.publisher.publish(msg)
            return

        self.publisher.publish(msg)

    def finish(self, reason: str, elapsed: float):
        self.publisher.publish(Twist())
        self.state = 'stopping'
        if not self.done:
            self.done = True
            self.get_logger().info(
                'Angular calibration complete: '
                f'{reason}; commanded_time={elapsed:.4f}s '
                f'odom_yaw={self.yaw:.4f} rad '
                f'target_yaw={self.target_yaw:.4f} rad'
            )
            self.create_timer(0.5, self.shutdown)

    @staticmethod
    def shutdown():
        rclpy.shutdown()


def parse_args(argv: Optional[Iterable[str]] = None):
    parser = argparse.ArgumentParser(
        description='Command a pure spin for angular calibration.',
    )
    parser.add_argument(
        '--angular-speed',
        type=float,
        default=0.05,
        help='Angular velocity in rad/s. Default: 0.05.',
    )
    parser.add_argument(
        '--duration',
        type=float,
        default=20.0,
        help='Maximum spin duration in seconds. Default: 20.0.',
    )
    parser.add_argument(
        '--target-yaw',
        type=float,
        default=4.0,
        help='Odometry yaw-change target in radians. Default: 4.0.',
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
    node = AngularCalibration(
        args.angular_speed,
        args.duration,
        args.topic,
        args.target_yaw,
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
