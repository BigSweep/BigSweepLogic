#!/usr/bin/env python3

import json
import math
import uuid

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger


class ExplorationSupervisor(Node):
    """Arbitrate right-wall mapping and traversal to selected frontiers."""

    WALL_FAILURES = {'MAPPING_STALLED', 'MOTION_STALLED', 'WALL_FOLLOWER_FAILED'}

    def __init__(self):
        super().__init__('exploration_supervisor')
        self.drive_stop_pub = self.create_publisher(
            String, '/drive/stop_requests', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.drive_stop_source = 'exploration-' + uuid.uuid4().hex
        self.drive_stop_sequence = 0
        self.drive_stop_asserted = False
        self.drive_stop_release_pending = False
        self.create_subscription(String, '/drive_authority/status', self.drive_stop_ack, 1)
        self.declare_parameter('auto_start', True)
        self.declare_parameter('cycle_frequency', 2.0)
        self.declare_parameter('handoff_delay', 0.75)
        self.declare_parameter('no_frontier_timeout', 15.0)
        self.declare_parameter('maximum_consecutive_failures', 3)
        self.declare_parameter('recovery_pause', 5.0)
        self.declare_parameter('expected_traversal_speed', 0.12)
        self.declare_parameter('traversal_time_multiplier', 2.0)
        self.declare_parameter('minimum_traversal_timeout', 60.0)
        self.declare_parameter('maximum_traversal_timeout', 1800.0)
        self.declare_parameter('navigation_stall_timeout', 45.0)
        self.declare_parameter('navigation_progress_distance', 0.15)
        self.declare_parameter('goal_change_distance', 0.25)
        self.declare_parameter('minimum_goal_commitment', 30.0)
        self.declare_parameter('replacement_cost_improvement', 0.40)
        self.declare_parameter('replacement_confirmations', 3)
        self.declare_parameter('replacement_candidate_radius', 0.75)
        self.declare_parameter('scan_timeout', 1.0)
        self.declare_parameter('startup_sensor_grace', 3.0)

        frequency = float(self.get_parameter('cycle_frequency').value)
        self.handoff_delay = float(self.get_parameter('handoff_delay').value)
        self.no_frontier_timeout = float(self.get_parameter('no_frontier_timeout').value)
        self.maximum_failures = int(
            self.get_parameter('maximum_consecutive_failures').value
        )
        self.recovery_pause = float(self.get_parameter('recovery_pause').value)
        self.expected_speed = float(self.get_parameter('expected_traversal_speed').value)
        self.time_multiplier = float(self.get_parameter('traversal_time_multiplier').value)
        self.minimum_timeout = float(self.get_parameter('minimum_traversal_timeout').value)
        self.maximum_timeout = float(self.get_parameter('maximum_traversal_timeout').value)
        self.nav_stall_timeout = float(self.get_parameter('navigation_stall_timeout').value)
        self.progress_distance = float(
            self.get_parameter('navigation_progress_distance').value
        )
        self.goal_change_distance = float(self.get_parameter('goal_change_distance').value)
        self.minimum_goal_commitment = float(
            self.get_parameter('minimum_goal_commitment').value
        )
        self.replacement_cost_improvement = float(
            self.get_parameter('replacement_cost_improvement').value
        )
        self.replacement_confirmations = int(
            self.get_parameter('replacement_confirmations').value
        )
        self.replacement_candidate_radius = float(
            self.get_parameter('replacement_candidate_radius').value
        )
        self.scan_timeout = float(self.get_parameter('scan_timeout').value)
        self.startup_sensor_grace = float(self.get_parameter('startup_sensor_grace').value)

        self.enabled = bool(self.get_parameter('auto_start').value)
        self.paused = False
        self.emergency_stopped = False
        self.state = 'STARTUP' if self.enabled else 'STOPPED'
        self.reason = 'automatic startup' if self.enabled else 'auto_start disabled'
        self.state_started = self.now_seconds()
        self.mapping_state = 'MAP_UNAVAILABLE'
        self.frontier_state = 'WAITING_FOR_DATA'
        self.frontier_goal = None
        self.frontier_path_cost = None
        self.no_frontier_since = None
        self.consecutive_failures = 0
        self.nav_goal_handle = None
        self.nav_goal = None
        self.nav_token = 0
        self.navigation_started = None
        self.navigation_timeout = None
        self.active_path_cost = None
        self.best_distance_remaining = None
        self.last_nav_progress = None
        self.replacement_candidate = None
        self.replacement_candidate_cost = None
        self.replacement_confirmation_count = 0
        self.last_scan_at = None
        self.last_mapping_status_at = None

        self.status_pub = self.create_publisher(String, '~/status', 10)
        self.blacklist_goal_pub = self.create_publisher(
            PoseStamped, '/frontier_selector/blacklist_goal', 10
        )
        self.create_subscription(
            String, '/mapping_progress_monitor/status', self.mapping_status_callback, 10
        )
        self.create_subscription(
            String, '/frontier_selector/status', self.frontier_status_callback, 10
        )
        self.create_subscription(
            PoseStamped, '/frontier_selector/selected_goal', self.frontier_goal_callback, 10
        )
        self.create_subscription(
            LaserScan, '/scan', self.scan_callback, qos_profile_sensor_data
        )
        self.create_service(SetBool, '~/set_enabled', self.set_enabled_callback)
        self.create_service(SetBool, '~/set_paused', self.set_paused_callback)
        self.create_service(
            SetBool, '~/set_emergency_stop', self.set_emergency_stop_callback
        )
        self.wall_client = self.create_client(
            SetBool, '/opencv_hallway_mapping_driver/set_enabled'
        )
        self.progress_reset_client = self.create_client(
            Trigger, '/mapping_progress_monitor/reset'
        )
        self.nav_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.create_timer(1.0 / max(frequency, 0.1), self.tick)
        self.get_logger().info('Exploration supervisor initialized')

    def now_seconds(self):
        return self.get_clock().now().nanoseconds * 1e-9

    @staticmethod
    def traversal_timeout(path_length, expected_speed, multiplier, minimum, maximum):
        """Allocate traversal time from path distance with conservative bounds."""
        if path_length is None or not math.isfinite(path_length):
            return maximum
        estimate = path_length / max(expected_speed, 0.01) * multiplier
        return min(maximum, max(minimum, estimate))

    @staticmethod
    def replacement_is_material(active_cost, candidate_cost, improvement):
        """Return whether a candidate path is sufficiently cheaper to switch."""
        if active_cost is None or candidate_cost is None:
            return False
        if not math.isfinite(active_cost) or not math.isfinite(candidate_cost):
            return False
        return candidate_cost <= active_cost * (1.0 - improvement)

    def transition(self, state, reason):
        if state != self.state:
            self.get_logger().info(f'{self.state} -> {state}: {reason}')
        self.state = state
        self.reason = reason
        self.state_started = self.now_seconds()

    def mapping_status_callback(self, msg):
        self.last_mapping_status_at = self.now_seconds()
        try:
            self.mapping_state = json.loads(msg.data).get('state', 'MAP_UNAVAILABLE')
        except (json.JSONDecodeError, TypeError, AttributeError):
            self.mapping_state = 'MAP_UNAVAILABLE'

    def frontier_status_callback(self, msg):
        try:
            status = json.loads(msg.data)
            self.frontier_state = status.get('state', 'WAITING_FOR_DATA')
            cost = status.get('path_cost_m')
            if cost is not None:
                self.frontier_path_cost = float(cost)
            if self.state == 'NAVIGATE_TO_FRONTIER':
                self.consider_frontier_replacement(status)
        except (json.JSONDecodeError, TypeError, ValueError, AttributeError):
            self.frontier_state = 'WAITING_FOR_DATA'

    def frontier_goal_callback(self, msg):
        # Keep the goal given to Nav2 stable. The continuously evaluated
        # frontier is retained as a possible next goal, but never preempts an
        # active traversal merely because the map changed.
        self.frontier_goal = msg

    def consider_frontier_replacement(self, status):
        """Confirm a materially better frontier before controlled preemption."""
        selected_x = status.get('selected_x')
        selected_y = status.get('selected_y')
        candidate_cost = status.get('path_cost_m')
        if None in (selected_x, selected_y, candidate_cost) or self.nav_goal is None:
            self.reset_replacement_candidate()
            return
        elapsed = self.now_seconds() - (self.navigation_started or self.now_seconds())
        change = math.hypot(
            float(selected_x) - self.nav_goal.pose.position.x,
            float(selected_y) - self.nav_goal.pose.position.y,
        )
        if (
            elapsed < self.minimum_goal_commitment
            or change <= self.goal_change_distance
            or not self.replacement_is_material(
                self.active_path_cost,
                float(candidate_cost),
                self.replacement_cost_improvement,
            )
        ):
            self.reset_replacement_candidate()
            return

        candidate = (float(selected_x), float(selected_y))
        if (
            self.replacement_candidate is not None
            and math.hypot(
                candidate[0] - self.replacement_candidate[0],
                candidate[1] - self.replacement_candidate[1],
            ) <= self.replacement_candidate_radius
        ):
            self.replacement_confirmation_count += 1
        else:
            self.replacement_candidate = candidate
            self.replacement_confirmation_count = 1
        self.replacement_candidate_cost = float(candidate_cost)
        if self.replacement_confirmation_count >= self.replacement_confirmations:
            goal = PoseStamped()
            goal.header.frame_id = self.nav_goal.header.frame_id
            goal.header.stamp = self.get_clock().now().to_msg()
            goal.pose.position.x = candidate[0]
            goal.pose.position.y = candidate[1]
            goal.pose.orientation.w = 1.0
            self.get_logger().info(
                'Replacing committed frontier after '
                f'{self.replacement_confirmation_count} confirmations: '
                f'{self.active_path_cost:.1f} m -> {candidate_cost:.1f} m'
            )
            self.cancel_navigation()
            self.nav_token += 1
            self.nav_goal_handle = None
            self.start_navigation(goal, float(candidate_cost))

    def reset_replacement_candidate(self):
        self.replacement_candidate = None
        self.replacement_candidate_cost = None
        self.replacement_confirmation_count = 0

    def scan_callback(self, msg):
        del msg
        self.last_scan_at = self.now_seconds()

    def set_enabled_callback(self, request, response):
        self.enabled = bool(request.data)
        if self.enabled:
            if not self.emergency_stopped:
                self.request_drive_stop(False)
            self.paused = False
            self.transition('STARTUP', 'operator enabled exploration')
        else:
            self.stop_motion('operator stopped exploration')
        response.success = True
        response.message = 'exploration enabled' if self.enabled else 'exploration stopped'
        return response

    def set_paused_callback(self, request, response):
        self.paused = bool(request.data)
        if self.paused:
            self.stop_motion('operator paused exploration', keep_enabled=True)
            self.transition('PAUSED', 'operator paused exploration')
        elif self.enabled:
            if not self.emergency_stopped:
                self.request_drive_stop(False)
            self.transition('STARTUP', 'operator resumed exploration')
        response.success = True
        response.message = 'exploration paused' if self.paused else 'exploration resumed'
        return response

    def set_emergency_stop_callback(self, request, response):
        self.emergency_stopped = bool(request.data)
        if self.emergency_stopped:
            self.stop_motion('autonomous emergency stop', keep_enabled=True)
            self.transition('EMERGENCY_STOP', 'autonomous emergency stop asserted')
        elif self.enabled and not self.paused:
            self.request_drive_stop(False)
            self.transition('STARTUP', 'autonomous emergency stop cleared')
        response.success = True
        response.message = (
            'autonomous emergency stop asserted'
            if self.emergency_stopped
            else 'autonomous emergency stop cleared'
        )
        return response

    def tick(self):
        now = self.now_seconds()
        if not self.enabled or self.paused or self.emergency_stopped:
            self.publish_status()
            return
        if self.motion_state() and not self.sensors_healthy(now):
            self.emergency_stopped = True
            self.stop_motion('required sensor data became stale', keep_enabled=True)
            self.transition('EMERGENCY_STOP', 'required sensor data became stale')
            self.publish_status()
            return
        if self.state == 'STARTUP':
            if self.startup_ready(now):
                self.enable_wall_follower()
        elif self.state == 'RIGHT_WALL_FOLLOWING':
            if self.mapping_state in self.WALL_FAILURES:
                self.disable_wall_follower()
                self.transition('HANDOFF_TO_FRONTIER', self.mapping_state)
        elif self.state == 'HANDOFF_TO_FRONTIER':
            if now - self.state_started >= self.handoff_delay:
                self.transition('WAIT_FOR_FRONTIER', 'wall command source released')
        elif self.state == 'WAIT_FOR_FRONTIER':
            self.wait_for_frontier(now)
        elif self.state == 'NAVIGATE_TO_FRONTIER':
            self.monitor_navigation(now)
        elif self.state == 'RECOVERY_PAUSE':
            if now - self.state_started >= self.recovery_pause:
                self.consecutive_failures = 0
                self.transition('WAIT_FOR_FRONTIER', 'failure recovery pause complete')
        self.publish_status()

    def startup_ready(self, now):
        checks = {
            'laser scan': (
                self.last_scan_at is not None
                and now - self.last_scan_at <= self.scan_timeout
            ),
            'mapping monitor': (
                self.last_mapping_status_at is not None
                and now - self.last_mapping_status_at <= 3.0
                and self.mapping_state != 'MAP_UNAVAILABLE'
            ),
            'frontier selector': self.frontier_state not in {
                'WAITING_FOR_DATA', 'PLANNER_UNAVAILABLE'
            },
            'right-wall service': self.wall_client.service_is_ready(),
            'Nav2 navigator': self.nav_client.server_is_ready(),
        }
        missing = [name for name, ready in checks.items() if not ready]
        if missing:
            elapsed = now - self.state_started
            self.reason = f"waiting for readiness: {', '.join(missing)} ({elapsed:.1f} s)"
            return False
        return True

    def sensors_healthy(self, now):
        if now - self.state_started < self.startup_sensor_grace:
            return True
        scan_fresh = self.last_scan_at is not None and now - self.last_scan_at <= self.scan_timeout
        mapping_fresh = (
            self.last_mapping_status_at is not None
            and now - self.last_mapping_status_at <= 3.0
            and self.mapping_state != 'MAP_UNAVAILABLE'
        )
        return scan_fresh and mapping_fresh

    def motion_state(self):
        return self.state in {
            'RIGHT_WALL_FOLLOWING', 'HANDOFF_TO_FRONTIER', 'NAVIGATE_TO_FRONTIER'
        }

    def enable_wall_follower(self):
        if not self.wall_client.service_is_ready():
            self.reason = 'waiting for right-wall follower service'
            return
        request = SetBool.Request()
        request.data = True
        self.wall_client.call_async(request)
        if self.progress_reset_client.service_is_ready():
            self.progress_reset_client.call_async(Trigger.Request())
        self.mapping_state = 'MAP_UNAVAILABLE'
        self.transition('RIGHT_WALL_FOLLOWING', 'right-wall follower enabled')

    def disable_wall_follower(self):
        if self.wall_client.service_is_ready():
            request = SetBool.Request()
            request.data = False
            self.wall_client.call_async(request)

    def wait_for_frontier(self, now):
        if self.frontier_state == 'FRONTIER_SELECTED' and self.frontier_goal is not None:
            self.no_frontier_since = None
            self.start_navigation(self.frontier_goal)
            return
        if self.frontier_state in {'NO_FRONTIERS', 'NO_REACHABLE_FRONTIERS'}:
            if self.no_frontier_since is None:
                self.no_frontier_since = now
            elif now - self.no_frontier_since >= self.no_frontier_timeout:
                self.transition('EXPLORATION_COMPLETE', 'no reachable frontiers remain')
        else:
            self.no_frontier_since = None

    def start_navigation(self, goal, path_cost=None):
        if not self.nav_client.server_is_ready():
            self.reason = 'waiting for NavigateToPose action server'
            return
        self.nav_token += 1
        token = self.nav_token
        request = NavigateToPose.Goal()
        request.pose = goal
        self.active_path_cost = (
            self.frontier_path_cost if path_cost is None else path_cost
        )
        self.navigation_timeout = self.traversal_timeout(
            self.active_path_cost,
            self.expected_speed,
            self.time_multiplier,
            self.minimum_timeout,
            self.maximum_timeout,
        )
        self.navigation_started = self.now_seconds()
        self.last_nav_progress = self.navigation_started
        self.best_distance_remaining = None
        self.reset_replacement_candidate()
        self.nav_goal = goal
        future = self.nav_client.send_goal_async(
            request, feedback_callback=lambda feedback: self.navigation_feedback(feedback, token)
        )
        future.add_done_callback(lambda result: self.navigation_goal_response(result, token))
        self.transition(
            'NAVIGATE_TO_FRONTIER',
            f'Nav2 traversal allowed {self.navigation_timeout:.1f} seconds',
        )

    def navigation_goal_response(self, future, token):
        if token != self.nav_token:
            return
        try:
            self.nav_goal_handle = future.result()
            if self.nav_goal_handle is None or not self.nav_goal_handle.accepted:
                self.navigation_failed('Nav2 rejected frontier goal', token)
                return
            result = self.nav_goal_handle.get_result_async()
            result.add_done_callback(lambda response: self.navigation_result(response, token))
        except Exception as error:
            self.navigation_failed(f'Nav2 goal request failed: {error}', token)

    def navigation_feedback(self, feedback, token):
        if token != self.nav_token:
            return
        remaining = float(feedback.feedback.distance_remaining)
        if (
            self.best_distance_remaining is None
            or remaining <= self.best_distance_remaining - self.progress_distance
        ):
            self.best_distance_remaining = remaining
            self.last_nav_progress = self.now_seconds()

    def navigation_result(self, future, token):
        if token != self.nav_token:
            return
        try:
            status = future.result().status
        except Exception as error:
            self.navigation_failed(f'Nav2 result failed: {error}', token)
            return
        self.nav_goal_handle = None
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.consecutive_failures = 0
            self.enable_wall_follower()
        elif status != GoalStatus.STATUS_CANCELED or self.state == 'NAVIGATE_TO_FRONTIER':
            self.navigation_failed(f'Nav2 finished with status {status}', token)

    def monitor_navigation(self, now):
        if self.navigation_started is None:
            return
        if now - self.navigation_started > self.navigation_timeout:
            self.cancel_navigation()
            self.navigation_failed('path-length traversal allowance expired', self.nav_token)
        elif self.last_nav_progress and now - self.last_nav_progress > self.nav_stall_timeout:
            self.cancel_navigation()
            self.navigation_failed('Nav2 distance remaining stopped decreasing', self.nav_token)

    def navigation_failed(self, reason, token):
        if token != self.nav_token:
            return
        self.nav_token += 1
        self.nav_goal_handle = None
        self.consecutive_failures += 1
        if self.nav_goal is not None:
            self.blacklist_goal_pub.publish(self.nav_goal)
        if self.consecutive_failures >= self.maximum_failures:
            self.transition('RECOVERY_PAUSE', reason)
        else:
            self.transition('WAIT_FOR_FRONTIER', reason)

    def cancel_navigation(self):
        if self.nav_goal_handle is not None:
            self.nav_goal_handle.cancel_goal_async()

    def stop_motion(self, reason, keep_enabled=False):
        self.request_drive_stop(True)
        self.cancel_navigation()
        self.nav_token += 1
        self.disable_wall_follower()
        if not keep_enabled:
            self.enabled = False
            self.transition('STOPPED', reason)

    def request_drive_stop(self, asserted):
        if asserted:
            self.drive_stop_asserted = True
            self.drive_stop_release_pending = False
        elif self.drive_stop_asserted:
            # Do not overwrite a revocation until the final authority saw it.
            self.drive_stop_release_pending = True
        self.publish_drive_stop()

    def drive_stop_ack(self, msg):
        try:
            status = json.loads(msg.data)
            acknowledged = self.drive_stop_source in status.get('stop_sources', [])
        except (ValueError, TypeError, AttributeError):
            return
        if acknowledged and self.drive_stop_release_pending:
            self.drive_stop_release_pending = False
            self.drive_stop_asserted = False
            self.publish_drive_stop()

    def publish_drive_stop(self):
        self.drive_stop_sequence += 1
        self.drive_stop_pub.publish(String(data=json.dumps({
            'source': self.drive_stop_source, 'sequence': self.drive_stop_sequence,
            'asserted': self.drive_stop_asserted})))

    def publish_status(self):
        self.publish_drive_stop()
        msg = String()
        msg.data = json.dumps({
            'session': self.drive_stop_source,
            'state': self.state,
            'reason': self.reason,
            'enabled': self.enabled,
            'paused': self.paused,
            'emergency_stopped': self.emergency_stopped,
            'mapping_state': self.mapping_state,
            'frontier_state': self.frontier_state,
            'frontier_path_cost_m': self.frontier_path_cost,
            'active_path_cost_m': self.active_path_cost,
            'navigation_timeout_s': self.navigation_timeout,
            'best_distance_remaining_m': self.best_distance_remaining,
            'consecutive_failures': self.consecutive_failures,
            'replacement_confirmation_count': self.replacement_confirmation_count,
        })
        self.status_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ExplorationSupervisor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.stop_motion('shutdown')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
