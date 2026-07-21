#!/usr/bin/env python3

import json
import math
from collections import deque

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Point, PoseStamped
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray


def frontier_clusters(data, width, height, minimum_size):
    """Return OpenCV 8-connected free-cell components bordering unknown."""
    grid = np.asarray(data, dtype=np.int16).reshape((height, width))
    free = grid == 0
    unknown = grid == -1
    adjacent_unknown = np.zeros_like(unknown)
    adjacent_unknown[1:, :] |= unknown[:-1, :]
    adjacent_unknown[:-1, :] |= unknown[1:, :]
    adjacent_unknown[:, 1:] |= unknown[:, :-1]
    adjacent_unknown[:, :-1] |= unknown[:, 1:]
    frontier = free & adjacent_unknown
    clusters = []
    count, labels, stats, _ = cv2.connectedComponentsWithStats(
        frontier.astype(np.uint8), connectivity=8
    )
    for label in range(1, count):
        if stats[label, cv2.CC_STAT_AREA] < minimum_size:
            continue
        clusters.append([
            (int(row), int(col)) for row, col in np.argwhere(labels == label)
        ])
    return clusters


def obstacle_clearance_map(data, width, height):
    """Return each known-free cell's OpenCV distance from unsafe map cells."""
    grid = np.asarray(data, dtype=np.int16).reshape((height, width))
    # Unknown cells define the frontier but are not confirmed obstacles.
    # Goal placement separately requires a known-space neighborhood.
    safe = np.where(grid <= 50, 255, 0).astype(np.uint8)
    return cv2.distanceTransform(safe, cv2.DIST_L2, 5)


def established_travel_heading(history, current_pose, lookback_distance):
    """Estimate sustained map-frame direction, falling back to current yaw."""
    for previous_x, previous_y in reversed(history):
        distance = math.hypot(
            current_pose[0] - previous_x, current_pose[1] - previous_y
        )
        if distance >= lookback_distance:
            return math.atan2(
                current_pose[1] - previous_y, current_pose[0] - previous_x
            )
    return current_pose[2]


def path_forward_metrics(path, robot_pose, travel_heading, lookahead=0.75):
    """Measure initial alignment and maximum forward gain along a global path."""
    if not path.poses:
        return 0.0, -1.0
    origin_x = robot_pose[0]
    origin_y = robot_pose[1]
    forward_x = math.cos(travel_heading)
    forward_y = math.sin(travel_heading)
    maximum_projection = 0.0
    initial_alignment = None
    for stamped in path.poses:
        dx = stamped.pose.position.x - origin_x
        dy = stamped.pose.position.y - origin_y
        distance = math.hypot(dx, dy)
        projection = dx * forward_x + dy * forward_y
        maximum_projection = max(maximum_projection, projection)
        if initial_alignment is None and distance >= lookahead:
            initial_alignment = projection / distance
    if initial_alignment is None:
        final = path.poses[-1].pose.position
        dx = final.x - origin_x
        dy = final.y - origin_y
        distance = math.hypot(dx, dy)
        initial_alignment = (
            (dx * forward_x + dy * forward_y) / distance
            if distance > 1e-6 else 1.0
        )
    return maximum_projection, initial_alignment


def path_length(path: Path):
    """Measure a path using consecutive poses."""
    return sum(
        math.hypot(
            second.pose.position.x - first.pose.position.x,
            second.pose.position.y - first.pose.position.y,
        )
        for first, second in zip(path.poses, path.poses[1:])
    )


def directional_frontier_value(
    robot_pose, goal, forward_weight, alignment_weight, reverse_penalty,
    maximum_forward_reward_distance,
):
    """Score a frontier as a forward-propagating exploration wave."""
    dx = goal[0] - robot_pose[0]
    dy = goal[1] - robot_pose[1]
    distance = math.hypot(dx, dy)
    forward_x = math.cos(robot_pose[2])
    forward_y = math.sin(robot_pose[2])
    projection = dx * forward_x + dy * forward_y
    alignment = projection / distance if distance > 1e-6 else 1.0
    reward = (
        forward_weight
        * min(max(projection, 0.0), maximum_forward_reward_distance)
        + alignment_weight * alignment
    )
    if projection < 0.0:
        reward -= reverse_penalty
    return reward, projection, alignment


class FrontierSelector(Node):
    """Select reachable exploration frontiers using Nav2 global path costs."""

    def __init__(self):
        super().__init__('frontier_selector')
        self.declare_parameter('map_topic', '/map')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('planner_action', '/compute_path_to_pose')
        self.declare_parameter('robot_base_frame', 'base_footprint')
        self.declare_parameter('minimum_cluster_size', 8)
        self.declare_parameter('obstacle_clearance', 0.45)
        self.declare_parameter('maximum_candidates', 10)
        self.declare_parameter('evaluation_frequency', 0.5)
        self.declare_parameter('replacement_margin', 0.20)
        self.declare_parameter('blacklist_duration', 120.0)
        self.declare_parameter('blacklist_radius', 0.75)
        self.declare_parameter('information_gain_weight', 2.0)
        self.declare_parameter('travel_cost_weight', 1.0)
        self.declare_parameter('heading_cost_weight', 0.25)
        self.declare_parameter('failure_cost_weight', 5.0)
        self.declare_parameter('forward_progress_weight', 4.0)
        self.declare_parameter('forward_alignment_weight', 12.0)
        self.declare_parameter('reverse_frontier_penalty', 30.0)
        self.declare_parameter('maximum_forward_reward_distance', 8.0)
        self.declare_parameter('travel_direction_lookback', 1.5)
        self.declare_parameter('minimum_forward_projection', 0.20)
        self.declare_parameter('forward_cone_half_angle', 1.75)

        self.minimum_cluster_size = int(self.get_parameter('minimum_cluster_size').value)
        self.obstacle_clearance = float(self.get_parameter('obstacle_clearance').value)
        self.maximum_candidates = int(self.get_parameter('maximum_candidates').value)
        frequency = float(self.get_parameter('evaluation_frequency').value)
        self.replacement_margin = float(self.get_parameter('replacement_margin').value)
        self.blacklist_duration = float(self.get_parameter('blacklist_duration').value)
        self.blacklist_radius = float(self.get_parameter('blacklist_radius').value)
        self.info_weight = float(self.get_parameter('information_gain_weight').value)
        self.travel_weight = float(self.get_parameter('travel_cost_weight').value)
        self.heading_weight = float(self.get_parameter('heading_cost_weight').value)
        self.failure_weight = float(self.get_parameter('failure_cost_weight').value)
        self.forward_weight = float(
            self.get_parameter('forward_progress_weight').value
        )
        self.alignment_weight = float(
            self.get_parameter('forward_alignment_weight').value
        )
        self.reverse_penalty = float(
            self.get_parameter('reverse_frontier_penalty').value
        )
        self.maximum_forward_reward_distance = float(
            self.get_parameter('maximum_forward_reward_distance').value
        )
        self.travel_direction_lookback = float(
            self.get_parameter('travel_direction_lookback').value
        )
        self.minimum_forward_projection = float(
            self.get_parameter('minimum_forward_projection').value
        )
        self.minimum_forward_alignment = math.cos(float(
            self.get_parameter('forward_cone_half_angle').value
        ))
        self.robot_base_frame = str(self.get_parameter('robot_base_frame').value)

        self.map_msg = None
        self.robot_pose = None
        self.selected = None
        self.selected_score = None
        self.blacklist = []
        self.generation = 0
        self.pending = 0
        self.candidate_queue = deque()
        self.results = []
        self.pose_history = deque(maxlen=500)
        self.travel_heading = None
        self.selected_path = None
        self.forward_candidate_count = 0

        self.goal_pub = self.create_publisher(PoseStamped, '~/selected_goal', 10)
        self.path_pub = self.create_publisher(Path, '~/selected_path', 10)
        self.status_pub = self.create_publisher(String, '~/status', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '~/markers', 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(
            OccupancyGrid, str(self.get_parameter('map_topic').value), self.map_callback, 10
        )
        self.create_subscription(
            Odometry, str(self.get_parameter('odom_topic').value), self.odom_callback, 20
        )
        self.create_subscription(
            PoseStamped, '~/blacklist_goal', self.blacklist_goal_callback, 10
        )
        self.create_service(Trigger, '~/blacklist_selected', self.blacklist_callback)
        self.path_client = ActionClient(
            self, ComputePathToPose, str(self.get_parameter('planner_action').value)
        )
        self.create_timer(1.0 / max(frequency, 0.1), self.evaluate)
        self.get_logger().info('Frontier selector ready; waiting for map and Nav2 planner')

    def now_seconds(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def map_callback(self, msg):
        self.map_msg = msg

    def odom_callback(self, msg):
        position = msg.pose.pose.position
        orientation = msg.pose.pose.orientation
        yaw = math.atan2(
            2.0 * (orientation.w * orientation.z + orientation.x * orientation.y),
            1.0 - 2.0 * (orientation.y ** 2 + orientation.z ** 2),
        )
        self.robot_pose = (position.x, position.y, yaw)

    def blacklist_callback(self, request, response):
        del request
        if self.selected is None:
            response.success = False
            response.message = 'no selected frontier to blacklist'
            return response
        self.blacklist.append(
            (self.selected[0], self.selected[1], self.now_seconds() + self.blacklist_duration)
        )
        self.selected = None
        self.selected_score = None
        response.success = True
        response.message = 'selected frontier temporarily blacklisted'
        return response

    def blacklist_goal_callback(self, msg):
        """Blacklist the exact navigation goal reported by the supervisor."""
        self.blacklist.append((
            msg.pose.position.x,
            msg.pose.position.y,
            self.now_seconds() + self.blacklist_duration,
        ))
        if self.selected is not None and math.hypot(
            msg.pose.position.x - self.selected[0],
            msg.pose.position.y - self.selected[1],
        ) < self.blacklist_radius:
            self.selected = None
            self.selected_score = None

    def evaluate(self):
        if self.map_msg is None:
            self.publish_status('WAITING_FOR_DATA', 0, 0)
            return
        self.update_robot_pose_from_tf()
        if self.robot_pose is None:
            self.publish_status('WAITING_FOR_DATA', 0, 0)
            return
        if self.pending:
            return
        if not self.path_client.server_is_ready():
            self.publish_status('PLANNER_UNAVAILABLE', 0, 0)
            return

        self.blacklist = [item for item in self.blacklist if item[2] > self.now_seconds()]
        msg = self.map_msg
        clusters = frontier_clusters(
            msg.data, msg.info.width, msg.info.height, self.minimum_cluster_size
        )
        clearance_map = obstacle_clearance_map(
            msg.data, msg.info.width, msg.info.height
        )
        candidates = []
        for cluster in clusters:
            goal = self.goal_for_cluster(cluster, msg, clearance_map)
            if goal is None or self.is_blacklisted(goal[0], goal[1]):
                continue
            distance = math.hypot(goal[0] - self.robot_pose[0], goal[1] - self.robot_pose[1])
            direction, projection, alignment = self.directional_value(goal)
            preliminary_cost = (
                distance - self.info_weight * math.sqrt(len(cluster)) - direction
            )
            candidates.append((
                preliminary_cost, goal, len(cluster), projection, alignment
            ))
        forward = [candidate for candidate in candidates if self.is_forward(candidate)]
        self.forward_candidate_count = len(forward)
        fallback = [candidate for candidate in candidates if not self.is_forward(candidate)]
        forward.sort(key=lambda item: math.hypot(
            item[1][0] - self.robot_pose[0], item[1][1] - self.robot_pose[1]
        ))
        fallback.sort(key=lambda item: item[0])
        candidates = (forward + fallback)[:self.maximum_candidates]
        self.publish_markers(candidates, msg.header.frame_id)
        if not candidates:
            self.selected = None
            self.selected_score = None
            self.publish_status('NO_FRONTIERS', len(clusters), 0)
            return

        self.generation += 1
        generation = self.generation
        self.pending = len(candidates)
        self.candidate_queue = deque(
            (goal, cluster_size) for _, goal, cluster_size, _, _ in candidates
        )
        self.results = []
        self.request_next_candidate(generation)

    def request_next_candidate(self, generation):
        """Submit one planner request at a time to avoid action preemption."""
        if generation != self.generation or not self.candidate_queue:
            return
        goal, cluster_size = self.candidate_queue.popleft()
        request = ComputePathToPose.Goal()
        request.goal = self.make_pose(
            goal[0], goal[1], self.map_msg.header.frame_id
        )
        request.use_start = False
        future = self.path_client.send_goal_async(request)
        future.add_done_callback(
            lambda result, g=goal, size=cluster_size, gen=generation:
            self.path_goal_callback(result, g, size, gen)
        )

    def path_goal_callback(self, future, goal, cluster_size, generation):
        if generation != self.generation:
            return
        try:
            goal_handle = future.result()
            if goal_handle is None or not goal_handle.accepted:
                self.finish_path_candidate(generation)
                return
            result_future = goal_handle.get_result_async()
            result_future.add_done_callback(
                lambda result, g=goal, size=cluster_size, gen=generation:
                self.path_result_callback(result, g, size, gen)
            )
        except Exception as error:  # Planner failures make this candidate unreachable.
            self.get_logger().debug(f'Frontier path request failed: {error}')
            self.finish_path_candidate(generation)

    def path_result_callback(self, future, goal, cluster_size, generation):
        if generation != self.generation:
            return
        try:
            response = future.result().result
            if response.path.poses:
                travel = path_length(response.path)
                bearing = math.atan2(
                    goal[1] - self.robot_pose[1], goal[0] - self.robot_pose[0]
                )
                heading = abs(math.atan2(
                    math.sin(bearing - self.robot_pose[2]),
                    math.cos(bearing - self.robot_pose[2]),
                ))
                failures = self.failure_count(goal[0], goal[1])
                direction, _, _ = self.directional_value(goal)
                travel_heading = (
                    self.travel_heading
                    if self.travel_heading is not None else self.robot_pose[2]
                )
                projection, alignment = path_forward_metrics(
                    response.path, self.robot_pose, travel_heading
                )
                score = (
                    self.info_weight * math.sqrt(cluster_size)
                    - self.travel_weight * travel
                    - self.heading_weight * heading
                    - self.failure_weight * failures
                    + direction
                )
                self.results.append((
                    score, goal, cluster_size, travel, projection, alignment,
                    response.path,
                ))
        except Exception as error:
            self.get_logger().debug(f'Frontier path result failed: {error}')
        self.finish_path_candidate(generation)

    def finish_path_candidate(self, generation):
        if generation != self.generation:
            return
        self.pending -= 1
        if self.pending == 0:
            self.finish_selection()
        else:
            self.request_next_candidate(generation)

    def finish_selection(self):
        if not self.results:
            self.publish_status('NO_REACHABLE_FRONTIERS', 0, 0)
            return
        forward_results = [result for result in self.results if self.is_forward(result)]
        selection_pool = forward_results or self.results
        selection_pool.sort(key=lambda item: (
            item[3], -item[5], -math.sqrt(item[2])
        ))
        best = selection_pool[0]
        best_score, best_goal, cluster_size, travel, _, _, best_path = best
        current = None
        if self.selected is not None:
            current = next(
                (
                    result for result in self.results
                    if math.hypot(
                        result[1][0] - self.selected[0], result[1][1] - self.selected[1]
                    ) < self.blacklist_radius
                ),
                None,
            )
        replace = current is None
        if not replace:
            current_score = current[0]
            improvement = best_score - current_score
            best_is_forward = self.is_forward(best)
            current_is_behind = not self.is_forward(current)
            replace = (
                (best_is_forward and current_is_behind)
                or improvement > abs(current_score) * self.replacement_margin
            )
        if replace:
            self.selected = best_goal
            self.selected_score = best_score
            self.selected_path = best_path
        else:
            self.selected_score = current[0]
            cluster_size = current[2]
            travel = current[3]
            self.selected_path = current[6]
        pose = self.make_pose(self.selected[0], self.selected[1], self.map_msg.header.frame_id)
        self.goal_pub.publish(pose)
        self.path_pub.publish(self.selected_path)
        self.publish_status('FRONTIER_SELECTED', cluster_size, len(self.results), travel)

    def directional_value(self, goal):
        heading = self.travel_heading if self.travel_heading is not None else self.robot_pose[2]
        directional_pose = (self.robot_pose[0], self.robot_pose[1], heading)
        return directional_frontier_value(
            directional_pose,
            goal,
            self.forward_weight,
            self.alignment_weight,
            self.reverse_penalty,
            self.maximum_forward_reward_distance,
        )

    def is_forward(self, candidate):
        return (
            candidate[3] >= self.minimum_forward_projection
            and candidate[4] >= self.minimum_forward_alignment
        )

    def goal_for_cluster(self, cluster, msg, clearance_map):
        center_row = sum(cell[0] for cell in cluster) / len(cluster)
        center_col = sum(cell[1] for cell in cluster) / len(cluster)
        grid = np.asarray(msg.data, dtype=np.int16).reshape((msg.info.height, msg.info.width))
        free_cells = np.argwhere(grid == 0)
        free_cells = sorted(
            free_cells,
            key=lambda cell: (cell[0] - center_row) ** 2 + (cell[1] - center_col) ** 2,
        )
        clearance_cells = self.obstacle_clearance / msg.info.resolution
        for row, col in free_cells[:200]:
            if (
                clearance_map[int(row), int(col)] >= clearance_cells
                and self.cell_is_inside_known_space(grid, int(row), int(col))
            ):
                return self.cell_to_world(int(row), int(col), msg)
        return None

    @staticmethod
    def cell_has_clearance(grid, row, col, radius):
        row_min, row_max = max(0, row - radius), min(grid.shape[0], row + radius + 1)
        col_min, col_max = max(0, col - radius), min(grid.shape[1], col + radius + 1)
        return not np.any(grid[row_min:row_max, col_min:col_max] > 50)

    @staticmethod
    def cell_is_inside_known_space(grid, row, col):
        row_min, row_max = max(0, row - 1), min(grid.shape[0], row + 2)
        col_min, col_max = max(0, col - 1), min(grid.shape[1], col + 2)
        return not np.any(grid[row_min:row_max, col_min:col_max] == -1)

    @staticmethod
    def cell_to_world(row, col, msg):
        orientation = msg.info.origin.orientation
        yaw = math.atan2(2.0 * orientation.w * orientation.z, 1.0 - 2.0 * orientation.z ** 2)
        local_x = (col + 0.5) * msg.info.resolution
        local_y = (row + 0.5) * msg.info.resolution
        return (
            msg.info.origin.position.x + math.cos(yaw) * local_x - math.sin(yaw) * local_y,
            msg.info.origin.position.y + math.sin(yaw) * local_x + math.cos(yaw) * local_y,
        )

    def is_blacklisted(self, x, y):
        return any(
            math.hypot(x - bx, y - by) < self.blacklist_radius
            for bx, by, _ in self.blacklist
        )

    def failure_count(self, x, y):
        return sum(
            math.hypot(x - bx, y - by) < self.blacklist_radius
            for bx, by, _ in self.blacklist
        )

    def update_robot_pose_from_tf(self):
        """Prefer map-frame TF over odometry coordinates when available."""
        frame = self.map_msg.header.frame_id or 'map'
        try:
            transform = self.tf_buffer.lookup_transform(frame, self.robot_base_frame, Time())
        except TransformException:
            return
        translation = transform.transform.translation
        orientation = transform.transform.rotation
        yaw = math.atan2(
            2.0 * (orientation.w * orientation.z + orientation.x * orientation.y),
            1.0 - 2.0 * (orientation.y ** 2 + orientation.z ** 2),
        )
        self.robot_pose = (translation.x, translation.y, yaw)
        current = (translation.x, translation.y)
        if (
            not self.pose_history
            or math.hypot(
                current[0] - self.pose_history[-1][0],
                current[1] - self.pose_history[-1][1],
            ) >= 0.10
        ):
            self.pose_history.append(current)
        self.travel_heading = established_travel_heading(
            self.pose_history, self.robot_pose, self.travel_direction_lookback
        )

    def make_pose(self, x, y, frame_id):
        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = frame_id or 'map'
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.orientation.w = 1.0
        return pose

    def publish_status(self, state, cluster_size, reachable, path_cost=None):
        msg = String()
        msg.data = json.dumps({
            'state': state,
            'cluster_size': cluster_size,
            'reachable_candidates': reachable,
            'path_cost_m': path_cost,
            'score': self.selected_score,
            'selected_x': self.selected[0] if self.selected else None,
            'selected_y': self.selected[1] if self.selected else None,
            'blacklisted_count': len(self.blacklist),
            'forward_projection_m': (
                self.directional_value(self.selected)[1] if self.selected else None
            ),
            'travel_heading_rad': self.travel_heading,
            'forward_candidate_count': self.forward_candidate_count,
        })
        self.status_pub.publish(msg)

    def publish_markers(self, candidates, frame_id):
        markers = MarkerArray()
        marker = Marker()
        marker.header.frame_id = frame_id or 'map'
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'frontier_candidates'
        marker.id = 0
        marker.type = Marker.POINTS
        marker.action = Marker.ADD
        marker.scale.x = 0.12
        marker.scale.y = 0.12
        marker.color.r = 0.1
        marker.color.g = 0.8
        marker.color.b = 1.0
        marker.color.a = 1.0
        for _, goal, _, _, _ in candidates:
            point = Point()
            point.x, point.y = goal
            marker.points.append(point)
        markers.markers.append(marker)
        self.marker_pub.publish(markers)


def main(args=None):
    rclpy.init(args=args)
    node = FrontierSelector()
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
