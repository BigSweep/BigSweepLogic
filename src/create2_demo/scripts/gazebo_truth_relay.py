#!/usr/bin/env python3
"""Republish Gazebo model states on a stable recording topic."""

from gazebo_msgs.msg import ModelStates
import rclpy
from rclpy.node import Node


class GazeboTruthRelay(Node):
    """Relay /gazebo/model_states for Robot Run Manager bags."""

    def __init__(self):
        super().__init__('gazebo_truth_relay')
        self.publisher = self.create_publisher(
            ModelStates,
            '/gazebo_truth/model_states',
            10,
        )
        self.create_subscription(
            ModelStates,
            '/gazebo/model_states',
            self.publisher.publish,
            10,
        )
        self.get_logger().info(
            'Relaying /gazebo/model_states to /gazebo_truth/model_states'
        )


def main():
    rclpy.init()
    node = GazeboTruthRelay()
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
