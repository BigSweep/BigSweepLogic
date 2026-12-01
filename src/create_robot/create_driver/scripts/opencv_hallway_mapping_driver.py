#!/usr/bin/env python3

import json
import math
import time
from typing import Optional, Tuple

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import SetBool


class OpenCvHallwayMappingDriver(Node):
    """Smooth, explicitly enabled right-wall follower for live SLAM mapping."""

    FOOTPRINT_FROM_LASER = (
        (1.05, 0.35), (1.05, -0.45),
        (-0.24, -0.45), (-0.24, 0.35),
    )

    def __init__(self):
        super().__init__('opencv_hallway_mapping_driver')

        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('cmd_topic', '/cmd_vel_opencv_mapping')
        self.declare_parameter('enabled', True)
        self.declare_parameter('linear_speed', 0.25)
        self.declare_parameter('crawl_speed', 0.12)
        self.declare_parameter('max_angular_speed', 0.45)
        self.declare_parameter('lookahead_distance', 1.2)
        self.declare_parameter('min_forward_distance', 0.25)
        self.declare_parameter('side_range', 2.2)
        self.declare_parameter('front_arc_deg', 26.0)
        self.declare_parameter('slow_distance', 0.85)
        self.declare_parameter('stop_distance', 0.45)
        self.declare_parameter('desired_single_wall_clearance', 1.0)
        self.declare_parameter('center_gain', 0.85)
        self.declare_parameter('heading_gain', 1.25)
        self.declare_parameter('min_wall_points', 5)
        self.declare_parameter('search_forward_when_uncertain', True)
        self.declare_parameter('search_angular_speed', 0.18)
        self.declare_parameter('command_timeout', 0.3)
        self.declare_parameter('max_scan_age', 0.3)
        self.declare_parameter('future_stamp_tolerance', 0.02)
        self.declare_parameter('min_front_valid_fraction', 0.5)
        self.declare_parameter('scan_frame', 'laser_frame')
        self.declare_parameter('debug_log_period', 1.0)
        self.declare_parameter('filter_alpha', 0.30)
        self.declare_parameter('command_filter_alpha', 0.35)
        self.declare_parameter('wall_lost_timeout', 10.0)
        self.declare_parameter('turn_left_speed', 0.30)
        self.declare_parameter('emergency_body_clearance', 0.15)

        for name in (
            'linear_speed', 'crawl_speed', 'max_angular_speed', 'lookahead_distance',
            'min_forward_distance', 'side_range', 'slow_distance', 'stop_distance',
            'desired_single_wall_clearance', 'center_gain', 'heading_gain',
            'search_angular_speed', 'command_timeout', 'debug_log_period',
            'filter_alpha', 'command_filter_alpha', 'wall_lost_timeout', 'turn_left_speed',
            'emergency_body_clearance',
            'max_scan_age', 'future_stamp_tolerance', 'min_front_valid_fraction',
        ):
            setattr(self, name, float(self.get_parameter(name).value))
        self.enabled = bool(self.get_parameter('enabled').value)
        self.front_arc = math.radians(float(self.get_parameter('front_arc_deg').value))
        self.min_wall_points = int(self.get_parameter('min_wall_points').value)
        self.scan_frame = str(self.get_parameter('scan_frame').value)
        if (not math.isfinite(self.command_timeout) or self.command_timeout <= 0.0
                or not math.isfinite(self.max_scan_age) or self.max_scan_age <= 0.0
                or not math.isfinite(self.future_stamp_tolerance)
                or self.future_stamp_tolerance < 0.0
                or not 0.0 < self.min_front_valid_fraction <= 1.0
                or not 0.0 < self.front_arc < math.pi or not self.scan_frame):
            raise ValueError('Invalid scan watchdog, coverage or frame configuration')
        self.search_forward_when_uncertain = bool(
            self.get_parameter('search_forward_when_uncertain').value
        )

        scan_topic = str(self.get_parameter('scan_topic').value)
        cmd_topic = str(self.get_parameter('cmd_topic').value)
        self.cmd_pub = self.create_publisher(Twist, cmd_topic, 10)
        self.status_pub = self.create_publisher(String, '~/status', 10)
        self.create_subscription(
            LaserScan, scan_topic, self.scan_callback, qos_profile_sensor_data
        )
        self.create_service(SetBool, '~/set_enabled', self.set_enabled_callback)
        # Keep the receipt deadman alive even when /clock pauses.
        self.watchdog_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(min(0.05, self.command_timeout / 2.0),
                          self.watchdog_callback, clock=self.watchdog_clock)

        self.last_scan_received = None
        self.last_scan_stamp = None
        self.last_debug_time = self.get_clock().now()
        self.last_cmd = Twist()
        self.filtered_right_y = None
        self.filtered_heading = None
        self.wall_lost_since = None
        self.state = 'FOLLOW_RIGHT_WALL' if self.enabled else 'DISABLED'

        self.get_logger().info(
            f'Right-wall mapping driver listening on {scan_topic}, publishing {cmd_topic}; '
            f'clearance={self.desired_single_wall_clearance:.2f} m'
        )

    def scan_callback(self, scan: LaserScan):
        if not self.enabled:
            self.publish_status('disabled', 0, None, None)
            return

        stamp = scan.header.stamp.sec * 1_000_000_000 + scan.header.stamp.nanosec
        error = self.scan_timing_error(stamp)
        if error is None and self.last_scan_stamp is not None and stamp <= self.last_scan_stamp:
            error = 'scan acquisition timestamp did not advance'
        if error is not None:
            self.stop_motion('STALE_SCAN', error)
            return
        self.last_scan_stamp = stamp
        self.last_scan_received = time.monotonic()

        target, status = self.compute_command(scan)
        cmd = self.smooth_command(target)
        self.last_cmd = cmd
        self.cmd_pub.publish(cmd)

        now = self.get_clock().now()
        if (now - self.last_debug_time).nanoseconds * 1e-9 >= self.debug_log_period:
            self.last_debug_time = now
            self.get_logger().info(status)

    def watchdog_callback(self):
        if not self.enabled:
            return
        age = (time.monotonic() - self.last_scan_received
               if self.last_scan_received is not None else float('inf'))
        if not 0.0 <= age <= self.command_timeout or self.scan_timing_error(
                self.last_scan_stamp) is not None:
            self.stop_motion('STALE_SCAN', 'waiting for a fresh scan')

    def scan_timing_error(self, stamp):
        if stamp is None or stamp <= 0:
            return 'missing acquisition timestamp'
        age = (self.get_clock().now().nanoseconds - stamp) * 1e-9
        if not -self.future_stamp_tolerance <= age <= self.max_scan_age:
            return 'scan acquisition timestamp outside allowed age'
        return None

    def reset_control_history(self):
        self.last_cmd = Twist()
        self.filtered_right_y = None
        self.filtered_heading = None
        self.wall_lost_since = None

    def stop_motion(self, state, reason):
        self.reset_control_history()
        self.state = state
        self.cmd_pub.publish(self.last_cmd)
        self.publish_status(reason, 0, None, None)

    def set_enabled_callback(self, request, response):
        requested = bool(request.data)
        if self.enabled and not requested:
            # Publish one stop and then remain silent so twist_mux releases Nav2.
            self.cmd_pub.publish(Twist())
        self.enabled = requested
        self.reset_control_history()
        self.last_scan_received = None
        self.last_scan_stamp = None
        self.state = 'FOLLOW_RIGHT_WALL' if requested else 'DISABLED'
        response.success = True
        response.message = (
            'right-wall follower enabled' if requested else 'right-wall follower disabled'
        )
        self.publish_status(response.message, 0, None, None)
        return response

    def compute_command(self, scan: LaserScan) -> Tuple[Twist, str]:
        cmd = Twist()
        error = self.scan_observation_error(scan)
        if error is not None:
            self.reset_control_history()
            self.state = 'INVALID_SCAN'
            self.publish_status(error, 0, None, None)
            return cmd, error
        points = self.scan_to_points(scan)
        front_min = self.front_clearance(scan)
        body_min = self.minimum_body_clearance(scan)

        if body_min < self.emergency_body_clearance:
            self.state = 'EMERGENCY_CLEARANCE_STOP'
            self.wall_lost_since = None
            self.publish_status('minimum body clearance', 0, body_min, front_min)
            return cmd, f'emergency stop: nearest body clearance {body_min:.2f} m'

        if front_min < self.stop_distance:
            self.state = 'TURN_LEFT'
            self.wall_lost_since = None
            cmd.angular.z = self.turn_left_speed
            self.publish_status('front obstacle', 0, None, front_min)
            return cmd, f'turn left: front obstacle {front_min:.2f} m'

        right = points[points[:, 1] < -0.10]
        right_line = self.fit_wall_line(right)
        if right_line:
            heading_error = right_line[2]
            body_clearance = self.wall_body_clearance(right_line)
            if self.filtered_right_y is None:
                self.filtered_right_y = body_clearance
                self.filtered_heading = heading_error
            else:
                a = self.filter_alpha
                self.filtered_right_y = (
                    a * body_clearance + (1.0 - a) * self.filtered_right_y
                )
                self.filtered_heading = a * heading_error + (1.0 - a) * self.filtered_heading
            body_clearance = self.filtered_right_y
            heading_error = self.filtered_heading

            clearance = body_clearance
            # Positive distance error means too far away: steer right (negative Z).
            angular = self.wall_steering(
                clearance,
                self.desired_single_wall_clearance,
                heading_error,
                self.center_gain,
                self.heading_gain,
                self.max_angular_speed,
            )
            linear = self.linear_speed
            if front_min < self.slow_distance or abs(angular) > 0.32:
                linear = min(linear, self.crawl_speed)

            self.wall_lost_since = None
            self.state = 'FOLLOW_RIGHT_WALL'
            cmd.linear.x = linear
            cmd.angular.z = angular
            self.publish_status('tracking', 2, clearance, front_min)
            return cmd, (
                f'right_clearance={clearance:.2f} m heading={heading_error:+.2f} rad '
                f'front={front_min:.2f} m cmd=({linear:.2f}, {angular:+.2f}) confidence=2'
            )

        now = self.get_clock().now()
        if self.wall_lost_since is None:
            self.wall_lost_since = now
        lost_age = (now - self.wall_lost_since).nanoseconds * 1e-9
        if self.search_forward_when_uncertain and lost_age <= self.wall_lost_timeout:
            self.state = 'SEARCH_RIGHT'
            cmd.linear.x = self.crawl_speed
            cmd.angular.z = -abs(self.search_angular_speed)
            self.publish_status('searching for right wall', 0, None, front_min)
            return cmd, f'search right: wall lost for {lost_age:.1f} s'

        self.state = 'WALL_LOST'
        self.publish_status('right wall lost', 0, None, front_min)
        return cmd, f'wall lost: no right wall for {lost_age:.1f} s'

    def smooth_command(self, target: Twist) -> Twist:
        # Protective stops and turn-only decisions must not inherit forward
        # motion or an opposite turn from the previous filter state.
        if target.linear.x == 0.0:
            self.reset_control_history()
            return target
        a = self.command_filter_alpha
        result = Twist()
        result.linear.x = a * target.linear.x + (1.0 - a) * self.last_cmd.linear.x
        result.angular.z = a * target.angular.z + (1.0 - a) * self.last_cmd.angular.z
        return result

    def scan_observation_error(self, scan):
        if scan.header.frame_id != self.scan_frame:
            return 'unexpected scan frame'
        if (len(scan.ranges) < 3
                or not all(math.isfinite(v) for v in (
                    scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max))
                or scan.angle_increment == 0.0
                or not 0.0 <= scan.range_min < scan.range_max):
            return 'invalid scan layout or range limits'
        ranges = np.asarray(scan.ranges, dtype=np.float32)
        angles = scan.angle_min + np.arange(ranges.size) * scan.angle_increment
        if angles.min() > -self.front_arc or angles.max() < self.front_arc:
            return 'scan does not cover the forward sector'
        front = np.abs(angles) <= self.front_arc
        valid = (np.isfinite(ranges) & (ranges >= max(scan.range_min, 0.05))
                 & (ranges <= scan.range_max))
        front_count = np.count_nonzero(front)
        if front_count < 3 or np.count_nonzero(valid & front) < max(
                3, self.min_front_valid_fraction * front_count):
            return 'insufficient observed forward space'
        return None

    @staticmethod
    def wall_steering(
        clearance: float,
        desired_clearance: float,
        heading_error: float,
        distance_gain: float,
        heading_gain: float,
        max_angular_speed: float,
    ) -> float:
        """Return ROS angular Z; negative turns toward a too-distant right wall."""
        distance_error = clearance - desired_clearance
        angular = -distance_gain * distance_error + heading_gain * heading_error
        return float(np.clip(angular, -max_angular_speed, max_angular_speed))

    def publish_status(
        self, detail: str, confidence: int, clearance: Optional[float], front: Optional[float]
    ):
        msg = String()
        msg.data = json.dumps({
            'state': self.state,
            'enabled': self.enabled,
            'detail': detail,
            'wall_confidence': confidence,
            'right_clearance_m': (
                clearance if clearance is not None and math.isfinite(clearance) else None
            ),
            'front_clearance_m': front if front is not None and math.isfinite(front) else None,
            'linear_x': self.last_cmd.linear.x,
            'angular_z': self.last_cmd.angular.z,
        })
        self.status_pub.publish(msg)

    def scan_to_points(self, scan: LaserScan) -> np.ndarray:
        ranges = np.asarray(scan.ranges, dtype=np.float32)
        angles = scan.angle_min + np.arange(ranges.size, dtype=np.float32) * scan.angle_increment
        valid = np.isfinite(ranges)
        valid &= ranges >= max(scan.range_min, 0.05)
        valid &= ranges <= min(scan.range_max, self.side_range + 1.0)
        ranges = ranges[valid]
        angles = angles[valid]
        x = ranges * np.cos(angles)
        y = ranges * np.sin(angles)
        roi = (x >= self.min_forward_distance) & (x <= self.lookahead_distance)
        roi &= np.abs(y) <= self.side_range
        if not np.any(roi):
            return np.zeros((0, 2), dtype=np.float32)
        return np.column_stack((x[roi], y[roi])).astype(np.float32)

    def front_clearance(self, scan: LaserScan) -> float:
        ranges = np.asarray(scan.ranges, dtype=np.float32)
        angles = scan.angle_min + np.arange(ranges.size, dtype=np.float32) * scan.angle_increment
        valid = (np.abs(angles) <= self.front_arc) & np.isfinite(ranges)
        valid &= ranges >= max(scan.range_min, 0.05)
        valid &= ranges <= scan.range_max
        if not np.any(valid):
            return float('inf')
        return self.body_clearance_for_rays(ranges[valid], angles[valid])

    @classmethod
    def body_clearance_for_rays(cls, ranges, angles):
        """Return minimum range from the footprint point nearest each impact."""
        support = np.asarray([
            max(
                math.cos(float(angle)) * x + math.sin(float(angle)) * y
                for x, y in cls.FOOTPRINT_FROM_LASER
            )
            for angle in angles
        ])
        return float(np.min(np.asarray(ranges) - support))

    def minimum_body_clearance(self, scan: LaserScan) -> float:
        ranges = np.asarray(scan.ranges, dtype=np.float32)
        angles = scan.angle_min + np.arange(ranges.size) * scan.angle_increment
        valid = np.isfinite(ranges)
        valid &= ranges >= max(scan.range_min, 0.05)
        valid &= ranges <= scan.range_max
        if not np.any(valid):
            return float('inf')
        return self.body_clearance_for_rays(ranges[valid], angles[valid])

    def fit_wall_line(self, points: np.ndarray) -> Optional[Tuple[float, float, float]]:
        if points.shape[0] < self.min_wall_points:
            return None
        fit = cv2.fitLine(points, cv2.DIST_HUBER, 0, 0.01, 0.01).reshape(-1)
        vx, vy, x0, y0 = map(float, fit)
        if abs(vx) < 1e-4:
            return None
        if vx < 0.0:
            vx, vy = -vx, -vy
        slope = vy / vx
        residual = points[:, 1] - (y0 + slope * (points[:, 0] - x0))
        keep = np.abs(residual) < 0.18
        if self.min_wall_points <= np.count_nonzero(keep) < points.shape[0]:
            fit = cv2.fitLine(points[keep], cv2.DIST_HUBER, 0, 0.01, 0.01).reshape(-1)
            vx, vy, x0, y0 = map(float, fit)
            if abs(vx) < 1e-4:
                return None
            if vx < 0.0:
                vx, vy = -vx, -vy
        return x0, y0, math.atan2(vy, vx)

    @staticmethod
    def line_y_at_x(line: Tuple[float, float, float], x: float) -> float:
        x0, y0, heading = line
        return y0 + math.tan(heading) * (x - x0)

    @classmethod
    def wall_body_clearance(cls, line: Tuple[float, float, float]) -> float:
        """Return fitted-wall clearance from the closest footprint corner."""
        x0, y0, heading = line
        normal_x = -math.sin(heading)
        normal_y = math.cos(heading)
        lidar_distance = -(normal_x * x0 + normal_y * y0)
        nearest_projection = min(
            normal_x * x + normal_y * y
            for x, y in cls.FOOTPRINT_FROM_LASER
        )
        return lidar_distance - max(0.0, -nearest_projection)


def main(args=None):
    rclpy.init(args=args)
    node = OpenCvHallwayMappingDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.cmd_pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
