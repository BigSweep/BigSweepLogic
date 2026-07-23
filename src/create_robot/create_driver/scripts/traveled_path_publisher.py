#!/usr/bin/env python3

import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


def moved_enough(previous, current, minimum_distance):
    """Return whether two XY positions are far enough apart to retain."""
    if previous is None:
        return True
    return math.hypot(current[0] - previous[0], current[1] - previous[1]) >= minimum_distance


class TraveledPathPublisher(Node):
    """Publish a bounded map-frame history of the robot's traveled path."""

    def __init__(self):
        super().__init__('traveled_path_publisher')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('robot_frame', 'base_footprint')
        self.declare_parameter('topic', '/robot_traveled_path')
        self.declare_parameter('sample_frequency', 5.0)
        self.declare_parameter('minimum_distance', 0.05)
        self.declare_parameter('maximum_poses', 20000)
        self.map_frame = str(self.get_parameter('map_frame').value)
        self.robot_frame = str(self.get_parameter('robot_frame').value)
        self.minimum_distance = float(self.get_parameter('minimum_distance').value)
        self.maximum_poses = int(self.get_parameter('maximum_poses').value)
        frequency = float(self.get_parameter('sample_frequency').value)
        qos = QoSProfile(depth=1)
        qos.reliability = ReliabilityPolicy.RELIABLE
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.publisher = self.create_publisher(
            Path, str(self.get_parameter('topic').value), qos
        )
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.path = Path()
        self.path.header.frame_id = self.map_frame
        self.last_position = None
        self.create_timer(1.0 / max(frequency, 0.1), self.sample)

    def sample(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                self.map_frame, self.robot_frame, Time()
            )
        except TransformException:
            return
        translation = transform.transform.translation
        current = (translation.x, translation.y)
        if not moved_enough(self.last_position, current, self.minimum_distance):
            return
        pose = PoseStamped()
        pose.header.frame_id = self.map_frame
        pose.header.stamp = transform.header.stamp
        pose.pose.position.x = translation.x
        pose.pose.position.y = translation.y
        pose.pose.position.z = translation.z
        pose.pose.orientation = transform.transform.rotation
        self.path.poses.append(pose)
        if len(self.path.poses) > self.maximum_poses:
            self.path.poses = self.path.poses[-self.maximum_poses:]
        self.path.header.stamp = pose.header.stamp
        self.last_position = current
        self.publisher.publish(self.path)


def main(args=None):
    rclpy.init(args=args)
    node = TraveledPathPublisher()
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
