#!/usr/bin/env python3

from dataclasses import dataclass
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.clock import Clock, ClockType


@dataclass
class InputState:
    priority: int
    timeout: float
    message: Twist = None
    received_at: float = None


class AutonomyTwistMux(Node):
    """Merge autonomous and operator Twist inputs by priority and freshness."""

    def __init__(self):
        super().__init__('autonomy_twist_mux')
        self.declare_parameter('output_topic', '/cmd_vel')
        self.declare_parameter('joystick_topic', '/cmd_vel_joy')
        self.declare_parameter('behavior_topic', '/cmd_vel_behaviors')
        self.declare_parameter('wall_topic', '/cmd_vel_opencv_mapping')
        self.declare_parameter('navigation_topic', '/cmd_vel_navigation')
        self.declare_parameter('input_timeout', 0.5)
        self.declare_parameter('publish_frequency', 50.0)

        timeout = float(self.get_parameter('input_timeout').value)
        if not math.isfinite(timeout) or timeout <= 0.0:
            raise ValueError('input_timeout must be finite and positive')
        self.inputs = {}
        topics = (
            ('joystick', 'joystick_topic', 100),
            ('behavior', 'behavior_topic', 50),
            ('wall', 'wall_topic', 20),
            ('navigation', 'navigation_topic', 10),
        )
        for name, parameter, priority in topics:
            topic = str(self.get_parameter(parameter).value)
            if not topic:
                continue
            self.inputs[name] = InputState(priority, timeout)
            self.create_subscription(
                Twist,
                topic,
                lambda message, source=name: self.input_callback(source, message),
                10,
            )
        output = str(self.get_parameter('output_topic').value)
        self.publisher = self.create_publisher(Twist, output, 10)
        frequency = float(self.get_parameter('publish_frequency').value)
        if not math.isfinite(frequency) or frequency <= 0.0:
            raise ValueError('publish_frequency must be finite and positive')
        self.last_source = None
        self.sent_idle_stop = False
        self.watchdog_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(1.0 / frequency, self.publish_selected, clock=self.watchdog_clock)
        self.get_logger().info(f'Autonomy velocity mux publishing {output}')

    def now_seconds(self):
        return time.monotonic()

    def input_callback(self, source, message):
        state = self.inputs[source]
        state.message = message
        state.received_at = self.now_seconds()

    @staticmethod
    def select_source(inputs, now):
        active = [
            (state.priority, name)
            for name, state in inputs.items()
            if state.message is not None
            and state.received_at is not None
            and 0.0 <= now - state.received_at <= state.timeout
        ]
        return max(active)[1] if active else None

    def publish_selected(self):
        source = self.select_source(self.inputs, self.now_seconds())
        if source is None:
            if not self.sent_idle_stop:
                self.publisher.publish(Twist())
                self.sent_idle_stop = True
            self.last_source = None
            return
        self.publisher.publish(self.inputs[source].message)
        self.sent_idle_stop = False
        if source != self.last_source:
            self.get_logger().info(f'Velocity control source: {source}')
            self.last_source = source


def main(args=None):
    rclpy.init(args=args)
    node = AutonomyTwistMux()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.publisher.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
