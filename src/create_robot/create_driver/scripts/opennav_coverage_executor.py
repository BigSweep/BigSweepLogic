#!/usr/bin/env python3

"""Compute an OpenNav coverage path and execute it with Nav2 FollowPath."""

import signal
import sys
import time

from action_msgs.msg import GoalStatus
from nav2_msgs.action import FollowPath
from opennav_coverage_msgs.action import ComputeCoveragePath
from opennav_coverage_msgs.msg import Coordinate, Coordinates
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node


class CoverageExecutor(Node):
    """Bridge OpenNav Coverage's computed path into Humble's controller."""

    def __init__(self):
        super().__init__('rectangular_coverage_executor')
        self.declare_parameter('field_x_min', 5.0)
        self.declare_parameter('field_x_max', 15.0)
        self.declare_parameter('field_y_min', -5.0)
        self.declare_parameter('field_y_max', 5.0)
        self.declare_parameter('route_type', 'BOUSTROPHEDON')
        self.declare_parameter('continuity_type', 'CONTINUOUS')
        self.declare_parameter('path_type', 'DUBIN')
        self.declare_parameter('controller_id', 'FollowPath')
        self._compute_client = ActionClient(
            self, ComputeCoveragePath, 'compute_coverage_path'
        )
        self._follow_client = ActionClient(self, FollowPath, 'follow_path')
        self._goal_handle = None
        self._stop_requested = False

    def request_stop(self):
        """Request action cancellation before process shutdown."""
        self._stop_requested = True
        if self._goal_handle is not None:
            future = self._goal_handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)

    def _wait_for_server(self, client, name):
        while rclpy.ok() and not self._stop_requested:
            if client.wait_for_server(timeout_sec=1.0):
                return True
            self.get_logger().info(f'Waiting for {name} action server...')
        return False

    def _field_polygon(self):
        x_min = self.get_parameter('field_x_min').value
        x_max = self.get_parameter('field_x_max').value
        y_min = self.get_parameter('field_y_min').value
        y_max = self.get_parameter('field_y_max').value
        if x_min >= x_max or y_min >= y_max:
            raise ValueError('field minimums must be smaller than maximums')
        polygon = Coordinates()
        for x, y in (
            (x_min, y_min),
            (x_min, y_max),
            (x_max, y_max),
            (x_max, y_min),
            (x_min, y_min),
        ):
            polygon.coordinates.append(Coordinate(axis1=x, axis2=y))
        return polygon

    def execute(self):
        """Plan and follow one complete field coverage task."""
        if not self._wait_for_server(
            self._compute_client, 'compute_coverage_path'
        ):
            return 1

        compute_goal = ComputeCoveragePath.Goal()
        compute_goal.frame_id = 'map'
        compute_goal.polygons.append(self._field_polygon())
        compute_goal.route_mode.mode = self.get_parameter('route_type').value
        compute_goal.path_mode.mode = self.get_parameter('path_type').value
        compute_goal.path_mode.continuity_mode = self.get_parameter(
            'continuity_type'
        ).value

        send_future = self._compute_client.send_goal_async(compute_goal)
        rclpy.spin_until_future_complete(self, send_future)
        compute_handle = send_future.result()
        if compute_handle is None or not compute_handle.accepted:
            self.get_logger().error('Coverage planning goal was rejected')
            return 1

        self._goal_handle = compute_handle
        result_future = compute_handle.get_result_async()
        while rclpy.ok() and not self._stop_requested:
            rclpy.spin_once(self, timeout_sec=0.1)
            if result_future.done():
                break
        if self._stop_requested:
            return 2
        wrapped_result = result_future.result()
        if (
            wrapped_result is None
            or wrapped_result.status != GoalStatus.STATUS_SUCCEEDED
            or wrapped_result.result.error_code != 0
        ):
            error = (
                wrapped_result.result.error_code
                if wrapped_result is not None else 'unknown'
            )
            self.get_logger().error(
                f'Coverage planning failed with error {error}'
            )
            return 1

        path = wrapped_result.result.nav_path
        if not path.poses:
            self.get_logger().error('Coverage planner returned an empty path')
            return 1
        self.get_logger().info(
            f'Coverage path contains {len(path.poses)} poses; following it'
        )
        if not self._wait_for_server(self._follow_client, 'follow_path'):
            return 1

        follow_goal = FollowPath.Goal()
        follow_goal.path = path
        follow_goal.controller_id = self.get_parameter('controller_id').value
        send_future = self._follow_client.send_goal_async(follow_goal)
        rclpy.spin_until_future_complete(self, send_future)
        follow_handle = send_future.result()
        if follow_handle is None or not follow_handle.accepted:
            self.get_logger().error('Nav2 rejected the coverage path')
            return 1

        self._goal_handle = follow_handle
        result_future = follow_handle.get_result_async()
        while rclpy.ok() and not self._stop_requested:
            rclpy.spin_once(self, timeout_sec=0.1)
            if result_future.done():
                break
        if self._stop_requested:
            return 2
        wrapped_result = result_future.result()
        if (
            wrapped_result is None
            or wrapped_result.status != GoalStatus.STATUS_SUCCEEDED
        ):
            status = (
                wrapped_result.status if wrapped_result is not None else 'unknown'
            )
            self.get_logger().error(
                f'Coverage execution failed with status {status}'
            )
            return 1
        self.get_logger().info('Coverage execution completed')
        return 0


def main():
    """Run the coverage bridge until completion or cancellation."""
    rclpy.init()
    node = CoverageExecutor()

    def stop_handler(_signum, _frame):
        node.request_stop()

    signal.signal(signal.SIGINT, stop_handler)
    signal.signal(signal.SIGTERM, stop_handler)
    try:
        return_code = node.execute()
    except (RuntimeError, ValueError) as exc:
        node.get_logger().error(str(exc))
        return_code = 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    time.sleep(0.05)
    return return_code


if __name__ == '__main__':
    sys.exit(main())
