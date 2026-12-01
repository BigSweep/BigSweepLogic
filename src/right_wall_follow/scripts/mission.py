#!/usr/bin/env python3
"""Fail-closed mission owner; explicit goals, asynchronous Nav2 cancellation."""
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import Twist, PoseStamped
from std_msgs.msg import String
from std_srvs.srv import Trigger
from nav2_msgs.action import NavigateToPose

class Mission(Node):
    def __init__(self):
        super().__init__('wall_mission')
        self.mode = 'IDLE'
        self.goal_handle = None
        self.pending = None
        self.cancel_deadline = 0.0
        self.epoch = time.monotonic()
        self.commands = {}
        self.wall = ('STOP', 0.0)
        self.pub = self.create_publisher(Twist, 'selected_cmd', 1)
        self.status = self.create_publisher(String, 'mission_mode', 1)
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        for name in ('wall', 'nav2'):
            self.create_subscription(Twist, name + '_cmd',
                                     lambda m, n=name: self.command(n, m), 1)
        self.create_subscription(String, 'wall_state', self.observation, 1)
        self.create_subscription(PoseStamped, 'relocation_goal', self.goal, 1)
        self.create_service(Trigger, 'start_wall', self.start)
        self.create_service(Trigger, 'stop', self.stop)
        self.create_timer(0.05, self.tick)
        self.create_timer(0.5, self.report)

    def gate(self, mode):
        self.mode = mode
        self.epoch = time.monotonic()
        self.commands.clear()
        self.pub.publish(Twist())

    def command(self, name, msg):
        # Twist carries no source stamp: use local receipt freshness, depth-one queue.
        values = (msg.linear.x, msg.linear.y, msg.linear.z,
                  msg.angular.x, msg.angular.y, msg.angular.z)
        if all(math.isfinite(x) for x in values):
            self.commands[name] = (time.monotonic(), msg)

    def observation(self, msg):
        self.wall = (msg.data, time.monotonic())

    def right_ready(self):
        return self.wall[0] == 'FOLLOW' and time.monotonic() - self.wall[1] < 0.25

    def start(self, request, response):
        if self.mode == 'IDLE' and self.right_ready() and self.goal_handle is None and self.pending is None:
            self.gate('WALL_FOLLOW')
            response.success = True
        else:
            response.message = 'Requires IDLE, no active goal, fresh reliable right boundary'
        return response

    def stop(self, request, response):
        self.gate('IDLE')
        if self.goal_handle:
            self.gate('CANCELLING')
            self.cancel_deadline = time.monotonic() + 2.0
            self.goal_handle.cancel_goal_async().add_done_callback(self.cancelled)
        elif self.pending:
            self.gate('FAULT')  # Late goal acceptance is cancelled in accepted().
        response.success = True
        return response

    def cancelled(self, future):
        try:
            result = future.result()
            if not result.goals_canceling:
                self.gate('FAULT')
            # Keep gated until terminal action result confirms termination.
        except Exception:
            self.gate('FAULT')

    def goal(self, msg):
        if self.mode not in ('IDLE', 'WALL_FOLLOW') or self.goal_handle or self.pending:
            return
        self.gate('TRANSITION')
        if not self.client.server_is_ready():
            self.gate('FAULT')
            return
        goal = NavigateToPose.Goal()
        goal.pose = msg
        self.cancel_deadline = time.monotonic() + 2.0
        self.pending = self.client.send_goal_async(goal)
        self.pending.add_done_callback(self.accepted)

    def accepted(self, future):
        self.pending = None
        try:
            self.goal_handle = future.result()
            if not self.goal_handle.accepted:
                self.goal_handle = None
                self.gate('FAULT')
                return
            self.goal_handle.get_result_async().add_done_callback(self.finished)
            if self.mode != 'TRANSITION':
                self.goal_handle.cancel_goal_async()
                self.gate('FAULT')
            else:
                self.gate('NAV2')
        except Exception:
            self.gate('FAULT')

    def finished(self, future):
        self.goal_handle = None
        # Never automatically resume cleaning: current pose must expose right wall.
        self.gate('IDLE' if self.mode != 'FAULT' else 'FAULT')

    def tick(self):
        now = time.monotonic()
        if self.mode in ('TRANSITION', 'CANCELLING') and now > self.cancel_deadline:
            self.gate('FAULT')
        owner = {'WALL_FOLLOW': 'wall', 'NAV2': 'nav2'}.get(self.mode)
        cmd = Twist()
        if owner:
            entry = self.commands.get(owner)
            if entry and entry[0] > self.epoch and now - entry[0] < 0.2:
                cmd = entry[1]
            elif now - self.epoch > 0.2:
                self.gate('FAULT')
            if owner == 'wall' and (now - self.wall[1] > 0.25 or self.wall[0] in ('STOP', 'BLOCKED')):
                self.gate('FAULT')
                cmd = Twist()
        self.pub.publish(cmd)

    def report(self):
        self.status.publish(String(data=self.mode))

def main():
    rclpy.init()
    node = Mission()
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
