"""Two process boundaries: geometry decisions and independent output supervision."""
import json
import math
import signal
import time

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from .controller import HallwayController
from .geometry import Envelope, scan_points
from .safety import Freshness, VelocityGate


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def planar_pose(q):
    values = (q.x, q.y, q.z, q.w)
    if (not all(math.isfinite(v) for v in values)
            or abs(sum(v * v for v in values) - 1.0) > 0.02):
        raise ValueError('invalid quaternion')
    # The planar geometry contract requires a level scan, not an unmodeled tilt.
    roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x*q.x + q.y*q.y))
    pitch = math.asin(max(-1, min(1, 2 * (q.w * q.y - q.z * q.x))))
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
    return roll, pitch, yaw


class SensorNode(Node):
    """Each process independently validates observations and TF; no blocking lookup."""
    def __init__(self, name):
        super().__init__(name)
        for key, value in {
            'scan_topic': '/scan', 'odom_topic': '/odom',
            'base_frame': 'base_footprint', 'odom_frame': 'odom',
            'max_sensor_age': 0.3,
            'footprint': [1.05, -0.26, 0.35, -0.45],
        }.items():
            self.declare_parameter(key, value)
        self.base_frame = self.get_parameter('base_frame').value
        self.odom_frame = self.get_parameter('odom_frame').value
        bounds = self.get_parameter('footprint').value
        if (len(bounds) != 4 or not all(math.isfinite(v) for v in bounds)
                or not bounds[1] < 0 < bounds[0] or not bounds[3] < 0 < bounds[2]):
            raise ValueError('footprint must be [front, rear, left, right], enclosing axle')
        self.envelope = Envelope(*bounds)
        age = float(self.get_parameter('max_sensor_age').value)
        if not math.isfinite(age) or age <= 0:
            raise ValueError('max_sensor_age must be finite and positive')
        self.scan_age, self.odom_age = Freshness(age), Freshness(age)
        self.points = None
        self.yaw = 0.0
        self.stationary = False
        self.sensor_reason = 'waiting for sensors'
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        sensor_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(LaserScan, self.get_parameter('scan_topic').value,
                                 self.scan_callback, sensor_qos)
        self.create_subscription(Odometry, self.get_parameter('odom_topic').value,
                                 self.odom_callback, 1)
        self.status_pub = self.create_publisher(String, '~/status', 1)
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.last_status_time = -math.inf

    def ros_now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def scan_callback(self, msg):
        if not self.scan_age.accept(stamp_seconds(msg.header.stamp), self.ros_now(), time.monotonic()):
            self.sensor_reason = 'scan acquisition time invalid'
            return
        try:
            transform = self.tf_buffer.lookup_transform(
                self.base_frame, msg.header.frame_id, Time.from_msg(msg.header.stamp),
                timeout=Duration(seconds=0.0))
            roll, pitch, yaw = planar_pose(transform.transform.rotation)
            if abs(roll) > 0.02 or abs(pitch) > 0.02:
                raise ValueError('scan is not planar in the axle frame')
            t = transform.transform.translation
            self.points = scan_points(msg.ranges, msg.angle_min, msg.angle_increment,
                                      msg.range_min, msg.range_max, (t.x, t.y, yaw))
        except (TransformException, ValueError) as error:
            self.scan_age.valid = False
            self.sensor_reason = str(error)

    def odom_callback(self, msg):
        if not self.odom_age.accept(stamp_seconds(msg.header.stamp), self.ros_now(), time.monotonic()):
            self.sensor_reason = 'odometry acquisition time invalid'
            return
        try:
            if msg.header.frame_id != self.odom_frame or msg.child_frame_id != self.base_frame:
                raise ValueError('unexpected odometry frame ownership')
            roll, pitch, self.yaw = planar_pose(msg.pose.pose.orientation)
            values = (msg.pose.pose.position.x, msg.pose.pose.position.y,
                      msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.angular.z)
            if not all(math.isfinite(v) for v in values) or abs(roll) > 0.1 or abs(pitch) > 0.1:
                raise ValueError('invalid planar odometry')
            self.stationary = (math.hypot(values[2], values[3]) <= 0.02 and abs(values[4]) <= 0.03)
        except ValueError as error:
            self.odom_age.valid = False
            self.stationary = False
            self.sensor_reason = str(error)

    def healthy(self):
        ros, mono = self.ros_now(), time.monotonic()
        return (self.points is not None and self.scan_age.current(ros, mono)
                and self.odom_age.current(ros, mono))

    def report(self, state, detail, v, w):
        # Diagnostics never own command timing; bounded to 2 Hz.
        now = time.monotonic()
        if now - self.last_status_time < 0.5:
            return
        self.last_status_time = now
        self.status_pub.publish(String(data=json.dumps({
            'state': state, 'detail': detail, 'v_m_s': v, 'w_rad_s': w,
            'sensor_issue': self.sensor_reason if not self.healthy() else None,
        })))


class GeometryNavigator(SensorNode):
    def __init__(self):
        super().__init__('geometry_navigator')
        self.declare_parameter('command_topic', '/geometry/cmd_vel_request')
        self.declare_parameter('speed', 0.20)
        self.declare_parameter('wall_clearance', 1.0)
        self.declare_parameter('enable_turns', False)
        self.controller = HallwayController(
            self.envelope, float(self.get_parameter('speed').value),
            float(self.get_parameter('wall_clearance').value), self.get_parameter('enable_turns').value)
        self.command_pub = self.create_publisher(
            TwistStamped, self.get_parameter('command_topic').value, 1)
        self.create_service(Trigger, '~/reset', self.reset_callback)
        self.create_timer(0.05, self.tick, clock=self.steady_clock)

    def reset_callback(self, request, response):
        del request
        response.success = self.healthy() and self.stationary
        response.message = ('controller reset' if response.success
                            else 'fresh sensors and observed stationarity required')
        if response.success:
            self.controller.reset()
        return response

    def tick(self):
        if not self.healthy():
            self.controller.reset()
            v, w, state, detail = 0.0, 0.0, 'SENSOR_HOLD', 'fresh scan, odometry and scan TF required'
        else:
            decision = self.controller.decide(self.points, self.yaw, time.monotonic())
            v, w, state, detail = decision.v, decision.w, decision.state, decision.detail
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.base_frame
        msg.twist.linear.x, msg.twist.angular.z = float(v), float(w)
        self.command_pub.publish(msg)
        self.report(state, detail, v, w)


class VelocitySafety(SensorNode):
    def __init__(self):
        super().__init__('velocity_safety')
        self.declare_parameter('input_topic', '/geometry/cmd_vel_request')
        # This default intentionally has no connection to the physical driver.
        self.declare_parameter('output_topic', '/geometry/checked_cmd_vel')
        self.gate = VelocityGate(self.envelope)
        self.estop_asserted = False
        self.command_age = Freshness(0.2)
        self.arm_ros_time = math.inf
        self.command_pub = self.create_publisher(Twist, self.get_parameter('output_topic').value, 1)
        self.create_subscription(
            TwistStamped, self.get_parameter('input_topic').value, self.command_callback, 1)
        self.create_subscription(Bool, '~/emergency_stop', self.emergency_callback, 1)
        self.create_service(SetBool, '~/set_enabled', self.enable_callback)
        self.create_service(Trigger, '~/reset', self.reset_callback)
        self.create_timer(0.02, self.tick, clock=self.steady_clock)

    def command_callback(self, msg):
        if not self.gate.armed:
            return
        now, receipt = self.ros_now(), time.monotonic()
        stamp = stamp_seconds(msg.header.stamp)
        unsupported = (msg.twist.linear.y, msg.twist.linear.z,
                       msg.twist.angular.x, msg.twist.angular.y)
        if (msg.header.frame_id != self.base_frame or stamp < self.arm_ros_time
                or any(value != 0.0 for value in unsupported)
                or not self.command_age.accept(stamp, now, receipt)):
            self.gate.halt('invalid command frame, age, generation or unsupported axis')
            self.command_pub.publish(Twist())
            return
        self.gate.receive(msg.twist.linear.x, msg.twist.angular.z, receipt, stamp, now)
        if self.gate.latched:
            self.command_pub.publish(Twist())

    def emergency_callback(self, msg):
        # False is not a reset or a motion permit.
        self.estop_asserted = bool(msg.data)
        if msg.data:
            self.gate.halt('emergency stop requested')
            self.command_pub.publish(Twist())

    def enable_callback(self, request, response):
        if request.data:
            if self.gate.armed:
                response.success = True
            else:
                response.success = self.gate.arm(
                    self.healthy() and not self.estop_asserted, self.stationary, time.monotonic())
                if response.success:
                    self.arm_ros_time = self.ros_now()
                    self.command_age = Freshness(0.2)
        else:
            self.gate.disarm()
            response.success = True
        self.command_pub.publish(Twist())
        response.message = self.gate.reason
        return response

    def reset_callback(self, request, response):
        del request
        response.success = self.gate.reset(self.healthy() and not self.estop_asserted, self.stationary)
        self.command_pub.publish(Twist())
        response.message = self.gate.reason
        return response

    def tick(self):
        healthy = self.healthy()
        if self.gate.command is not None:
            healthy = healthy and self.command_age.current(self.ros_now(), time.monotonic())
        v, w = self.gate.tick(self.points, healthy, time.monotonic())
        msg = Twist()
        msg.linear.x, msg.angular.z = float(v), float(w)
        self.command_pub.publish(msg)
        self.report('LATCHED' if self.gate.latched else 'ARMED' if self.gate.armed else 'DISARMED',
                    self.gate.reason, v, w)


def run(node_class):
    stop_requested = False

    def request_stop(signum, frame):
        nonlocal stop_requested
        stop_requested = True

    # Signals record intent only: no asynchronous exception interrupts a
    # command publication or re-enters cleanup on repeated launch signals.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    handlers = {sig: signal.signal(sig, request_stop) for sig in (signal.SIGINT, signal.SIGTERM)}
    node = None
    executor = SingleThreadedExecutor()
    try:
        node = node_class()
        executor.add_node(node)
        while rclpy.ok() and not stop_requested:
            executor.spin_once(timeout_sec=0.05)
    except ExternalShutdownException:
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                msg = Twist() if node_class is VelocitySafety else TwistStamped()
                node.command_pub.publish(msg)
            executor.remove_node(node)
            node.destroy_node()
        executor.shutdown()
        rclpy.try_shutdown()
        for sig, previous in handlers.items():
            signal.signal(sig, previous)


def navigator_main():
    run(GeometryNavigator)


def safety_main():
    run(VelocitySafety)
