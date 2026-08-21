#!/usr/bin/env python3

import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Int32MultiArray


class MotorCommandSimAdapter(Node):
    """Apply generic_motor_driver motor polarity/wiring math before Gazebo."""

    def __init__(self):
        super().__init__('motor_command_sim_adapter')

        self.input_topic = self.declare_parameter('input_topic', '/cmd_vel').value
        self.output_topic = self.declare_parameter('output_topic', '/cmd_vel_motor_sim').value
        self.motor_speeds_topic = self.declare_parameter(
            'motor_speeds_topic', '/sim_motor_speeds'
        ).value

        self.wheel_base = float(self.declare_parameter('wheel_base', 0.61).value)
        self.linear_command_sign = self._sign(
            self.declare_parameter('linear_command_sign', -1.0).value
        )
        self.max_motor_speed = float(
            self.declare_parameter('max_motor_speed', 980.0).value
        )
        self.invert_left_motor = bool(
            self.declare_parameter('invert_left_motor', False).value
        )
        self.invert_right_motor = bool(
            self.declare_parameter('invert_right_motor', True).value
        )
        self.swap_motors = bool(self.declare_parameter('swap_motors', True).value)

        self.cmd_pub = self.create_publisher(Twist, self.output_topic, 10)
        self.motor_pub = self.create_publisher(
            Int32MultiArray, self.motor_speeds_topic, 10
        )
        self.create_subscription(Twist, self.input_topic, self._cmd_vel_callback, 10)

        self.get_logger().info(
            'Sim motor adapter: %s -> %s, motor speeds -> %s, '
            'invert_left=%s invert_right=%s swap=%s linear_sign=%s'
            % (
                self.input_topic,
                self.output_topic,
                self.motor_speeds_topic,
                self.invert_left_motor,
                self.invert_right_motor,
                self.swap_motors,
                self.linear_command_sign,
            )
        )

    @staticmethod
    def _sign(value):
        return 1.0 if float(value) >= 0.0 else -1.0

    def _clamp(self, value):
        return max(-self.max_motor_speed, min(self.max_motor_speed, value))

    def _cmd_vel_callback(self, msg):
        linear = self.linear_command_sign * msg.linear.x
        angular = msg.angular.z

        left_speed = self._clamp((linear + angular * self.wheel_base / 2.0) * 1000.0)
        right_speed = self._clamp((linear - angular * self.wheel_base / 2.0) * 1000.0)

        base_left = -left_speed if self.invert_left_motor else left_speed
        base_right = -right_speed if self.invert_right_motor else right_speed

        if self.swap_motors:
            m1 = base_right
            m2 = base_left
        else:
            m1 = base_left
            m2 = base_right

        motor_msg = Int32MultiArray()
        motor_msg.data = [int(m1), int(m2)]
        self.motor_pub.publish(motor_msg)

        if self.swap_motors:
            logical_left = m2
            logical_right = m1
        else:
            logical_left = m1
            logical_right = m2

        if self.invert_left_motor:
            logical_left = -logical_left
        if self.invert_right_motor:
            logical_right = -logical_right

        left_mps = logical_left / 1000.0
        right_mps = logical_right / 1000.0

        out = Twist()
        out.linear.x = self.linear_command_sign * (left_mps + right_mps) / 2.0
        out.angular.z = (left_mps - right_mps) / self.wheel_base
        if not math.isfinite(out.angular.z):
            out.angular.z = 0.0
        self.cmd_pub.publish(out)


def main():
    rclpy.init()
    node = MotorCommandSimAdapter()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
