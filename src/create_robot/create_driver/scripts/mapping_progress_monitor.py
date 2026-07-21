#!/usr/bin/env python3

import json
import math
from collections import deque
import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger


class MappingProgressMetrics:
    """Maintain rolling information-gain and travel-distance measurements."""

    def __init__(self, progress_window: float, motion_window: float):
        self.progress_window = progress_window
        self.motion_window = motion_window
        self.previous_grid = None
        self.previous_metadata = None
        self.previous_known_count = 0
        self.cumulative_area = 0.0
        self.cumulative_distance = 0.0
        self.previous_pose = None
        self.area_history = deque()
        self.motion_history = deque()

    def update_map(self, msg: OccupancyGrid, stamp: float):
        grid = tuple(msg.data)
        metadata = (
            msg.info.width,
            msg.info.height,
            msg.info.resolution,
            msg.info.origin.position.x,
            msg.info.origin.position.y,
        )
        known_count = sum(value != -1 for value in grid)
        newly_known = 0
        if self.previous_grid is not None:
            if metadata == self.previous_metadata:
                newly_known = sum(
                    old == -1 and new != -1
                    for old, new in zip(self.previous_grid, grid)
                )
            else:
                # SLAM maps commonly expand or shift their origin. Net known-cell
                # growth avoids treating copied cells at new indices as discoveries.
                newly_known = max(0, known_count - self.previous_known_count)
        self.cumulative_area += newly_known * msg.info.resolution ** 2
        self.previous_grid = grid
        self.previous_metadata = metadata
        self.previous_known_count = known_count
        self.area_history.append((stamp, self.cumulative_area))
        self._trim(self.area_history, stamp - self.progress_window)

    def update_pose(self, x: float, y: float, stamp: float):
        if self.previous_pose is not None:
            self.cumulative_distance += math.hypot(
                x - self.previous_pose[0], y - self.previous_pose[1]
            )
        self.previous_pose = (x, y)
        self.motion_history.append((stamp, self.cumulative_distance))
        self._trim(self.motion_history, stamp - self.motion_window)

    @staticmethod
    def _trim(history: deque, cutoff: float):
        while len(history) > 1 and history[1][0] <= cutoff:
            history.popleft()

    @staticmethod
    def _delta(history: deque) -> float:
        return history[-1][1] - history[0][1] if len(history) >= 2 else 0.0

    @property
    def newly_known_area(self) -> float:
        return self._delta(self.area_history)

    @property
    def motion_distance(self) -> float:
        return self._delta(self.motion_history)

    def has_full_progress_window(self, now: float) -> bool:
        return (
            bool(self.area_history)
            and now - self.area_history[0][0] >= self.progress_window * 0.9
        )

    def has_full_motion_window(self, now: float) -> bool:
        return (
            bool(self.motion_history)
            and now - self.motion_history[0][0] >= self.motion_window * 0.9
        )


class MappingProgressMonitor(Node):
    """Classify whether robot motion is still producing useful map information."""

    def __init__(self):
        super().__init__('mapping_progress_monitor')
        self.declare_parameter('map_topic', '/map')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter(
            'wall_status_topic', '/opencv_hallway_mapping_driver/status'
        )
        self.declare_parameter('evaluation_frequency', 1.0)
        self.declare_parameter('progress_window', 25.0)
        self.declare_parameter('minimum_residence_time', 15.0)
        self.declare_parameter('stagnation_confirmations', 3)
        self.declare_parameter('minimum_new_area', 0.50)
        self.declare_parameter('motion_window', 10.0)
        self.declare_parameter('minimum_motion', 0.10)
        self.declare_parameter('data_timeout', 3.0)

        self.frequency = float(self.get_parameter('evaluation_frequency').value)
        self.progress_window = float(self.get_parameter('progress_window').value)
        self.minimum_residence_time = float(
            self.get_parameter('minimum_residence_time').value
        )
        self.required_confirmations = int(
            self.get_parameter('stagnation_confirmations').value
        )
        self.minimum_new_area = float(self.get_parameter('minimum_new_area').value)
        self.motion_window = float(self.get_parameter('motion_window').value)
        self.minimum_motion = float(self.get_parameter('minimum_motion').value)
        self.data_timeout = float(self.get_parameter('data_timeout').value)

        self.metrics = MappingProgressMetrics(self.progress_window, self.motion_window)
        self.started_at = self.now_seconds()
        self.last_map_at = None
        self.last_odom_at = None
        self.wall_state = 'UNKNOWN'
        self.stagnant_evaluations = 0

        self.status_pub = self.create_publisher(String, '~/status', 10)
        self.create_subscription(
            OccupancyGrid, str(self.get_parameter('map_topic').value), self.map_callback, 10
        )
        self.create_subscription(
            Odometry, str(self.get_parameter('odom_topic').value), self.odom_callback, 20
        )
        self.create_subscription(
            String,
            str(self.get_parameter('wall_status_topic').value),
            self.wall_status_callback,
            10,
        )
        self.create_service(Trigger, '~/reset', self.reset_callback)
        self.create_timer(1.0 / max(self.frequency, 0.1), self.evaluate)
        self.get_logger().info(
            f'Mapping progress monitor: {self.progress_window:.0f} s window, '
            f'{self.minimum_new_area:.2f} m^2 minimum gain'
        )

    def now_seconds(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def map_callback(self, msg: OccupancyGrid):
        now = self.now_seconds()
        self.last_map_at = now
        self.metrics.update_map(msg, now)

    def odom_callback(self, msg: Odometry):
        now = self.now_seconds()
        self.last_odom_at = now
        position = msg.pose.pose.position
        self.metrics.update_pose(position.x, position.y, now)

    def wall_status_callback(self, msg: String):
        try:
            self.wall_state = str(json.loads(msg.data).get('state', 'UNKNOWN'))
        except (json.JSONDecodeError, TypeError, AttributeError):
            self.wall_state = 'UNKNOWN'

    def reset_callback(self, request, response):
        del request
        self.metrics = MappingProgressMetrics(self.progress_window, self.motion_window)
        self.started_at = self.now_seconds()
        self.last_map_at = None
        self.last_odom_at = None
        self.stagnant_evaluations = 0
        response.success = True
        response.message = 'mapping progress window reset'
        return response

    def evaluate(self):
        now = self.now_seconds()
        state, detail = self.classify(now)
        output = String()
        output.data = json.dumps({
            'state': state,
            'detail': detail,
            'newly_known_area_m2': round(self.metrics.newly_known_area, 3),
            'motion_distance_m': round(self.metrics.motion_distance, 3),
            'stagnant_evaluations': self.stagnant_evaluations,
            'required_stagnant_evaluations': self.required_confirmations,
            'wall_state': self.wall_state,
        })
        self.status_pub.publish(output)

    def classify(self, now: float):
        if self.last_map_at is None or now - self.last_map_at > self.data_timeout:
            self.stagnant_evaluations = 0
            return 'MAP_UNAVAILABLE', 'occupancy grid has not arrived recently'
        if self.wall_state == 'WALL_LOST':
            self.stagnant_evaluations = 0
            return 'WALL_FOLLOWER_FAILED', 'right-wall follower reported WALL_LOST'
        if now - self.started_at < self.minimum_residence_time:
            self.stagnant_evaluations = 0
            return 'MAPPING_PROGRESS', 'minimum behavior residence time is active'
        if (
            self.last_odom_at is not None
            and self.metrics.has_full_motion_window(now)
            and self.metrics.motion_distance < self.minimum_motion
        ):
            self.stagnant_evaluations += 1
            if self.stagnant_evaluations >= self.required_confirmations:
                return 'MOTION_STALLED', 'robot displacement is below the motion threshold'
            return 'MAPPING_PROGRESS', 'confirming possible motion stall'
        if (
            self.metrics.has_full_progress_window(now)
            and self.metrics.newly_known_area < self.minimum_new_area
        ):
            self.stagnant_evaluations += 1
            if self.stagnant_evaluations >= self.required_confirmations:
                return 'MAPPING_STALLED', 'newly mapped area is below the progress threshold'
            return 'MAPPING_PROGRESS', 'confirming possible mapping stall'
        self.stagnant_evaluations = 0
        return 'MAPPING_PROGRESS', 'mapping information gain is healthy'


def main(args=None):
    rclpy.init(args=args)
    node = MappingProgressMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
