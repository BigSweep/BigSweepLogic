#!/usr/bin/env python3
# Copyright 2026 jjhollad
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Distance-limited forward calibration with individual encoder feedback.

Physical feedback conversion is read from the running motor driver. This node
only publishes the calibration input; it never arms or resets drive authority.
"""
import argparse
import json
import math
import signal
import time

from geometry_msgs.msg import Twist
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rcl_interfaces.srv import GetParameters
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool


class WheelBalance:
    """Balance encoder travel with a bounded, per-run differential trim."""

    MAX_SPLIT = 0.09  # Half the left/right command difference, in m/s.
    LOOKAHEAD = 0.40  # Seconds of measured relative speed to anticipate.
    START_LOOKAHEAD = 0.30  # Limit extrapolation during breakaway.
    CORRECTION_MEMORY = 0.25  # Seconds to smooth recent steering effort.
    PENDING_GAIN = 0.20  # Estimated gap change per unit of recent split, in seconds.
    SLOW_GAP = 0.005
    CATCHUP_GAP = 0.012
    ROLLING_CAP = 0.12  # Forward command at full correction while rolling.
    LOW_SPEED_CAP = 0.21  # Allow more follower command as both wheels slow.
    ROLLING_SPEED = 0.02  # Measured wheel speed in m/s.

    def __init__(self, target, speed):
        self.target = target
        self.speed = speed
        self.previous_speed = 0.0
        self.trim = 0.0
        self.recent_correction = 0.0
        self.wheel_base = 0.57

    def command(self, left, right, dt, velocities=(0., 0.)):
        if not all(math.isfinite(x) for x in (left, right, dt)) or dt <= 0:
            raise ValueError('Invalid wheel travel or clock interval')
        if min(left, right) < -.005:
            raise ValueError('Reverse wheel travel detected')
        if abs(left - right) > .02:
            raise ValueError('Wheel travel mismatch exceeded 2 cm')
        if max(left, right) > self.target + .03:
            raise ValueError('Wheel travel exceeded target bound')
        if not all(math.isfinite(x) for x in velocities) or max(map(abs, velocities)) > .20:
            raise ValueError('Invalid wheel speed or measured speed exceeds 0.20 m/s')
        remaining = self.target - (left + right) / 2
        if remaining <= 0:
            return 0.0, 0.0
        desired = min(self.speed, max(.02, .4 * remaining))
        error = desired - sum(velocities)/2
        gap = left - right
        both_rolling = min(1., max(0., min(velocities) / self.ROLLING_SPEED))
        horizon = self.START_LOOKAHEAD + both_rolling * (self.LOOKAHEAD - self.START_LOOKAHEAD)
        projected = gap + horizon * (velocities[0] - velocities[1])
        # Restore speed slowly while the wheels are still catching up.
        acceleration = .05 if abs(gap) > .002 else .15
        change = max(-2.*dt, min(acceleration * dt, 6.*error*dt))
        # Positive split slows the left wheel. Keep the forward cap above
        # the split, so full correction cannot pin the leader at zero.
        split_cap = min(self.MAX_SPLIT, .35 * self.wheel_base / 2)
        worst_gap = max(abs(gap), abs(projected))
        severity = min(1., max(0., (worst_gap - self.SLOW_GAP) /
                               (self.CATCHUP_GAP - self.SLOW_GAP)))
        # A 0/180 motor command stalled the recorded 1 m run. Ease the
        # slowdown only when BOTH wheels are slow. This is an upper bound:
        # the speed loop still controls acceleration and endpoint braking.
        rolling = min(1., max(map(abs, velocities)) / self.ROLLING_SPEED)
        catchup_cap = self.LOW_SPEED_CAP - rolling * (self.LOW_SPEED_CAP - self.ROLLING_CAP)
        speed_cap = .25 - severity * (.25 - catchup_cap)
        self.previous_speed = max(0., min(speed_cap, self.previous_speed + change))
        # Reserve a quarter of the forward input for the leader during ramps.
        limit = min(split_cap, .75 * self.previous_speed)

        # Discount steering effort that may still be taking effect. At
        # standstill keep full breakaway assistance. Taper the extra boost
        # smoothly through zero when a crossover is imminent.
        pending = both_rolling * self.PENDING_GAIN * self.recent_correction
        boost = .03 * severity * max(-1., min(1., projected / .008))
        feedback = 5. * (projected - pending) + boost

        # Learn drag only from persistent gaps while both wheels are moving.
        # Unwind stale trim as soon as a change of leader is predicted.
        if projected * self.trim < 0:
            self.trim *= max(0., 1. - 6. * dt)
        persistent = gap * projected > 0 and abs(projected) >= .6 * abs(gap)
        if persistent and min(velocities) > .002 and (
                abs(feedback + self.trim) < limit or gap * self.trim < 0):
            self.trim = max(-.08, min(.08, self.trim + 2. * projected * dt))
        split = max(-limit, min(limit, feedback + self.trim))
        weight = min(1., dt / self.CORRECTION_MEMORY)
        self.recent_correction += weight * (split - self.trim - self.recent_correction)
        return self.previous_speed, 2. * split / self.wheel_base


class LinearCalibration(Node):
    """Regulate equal wheel travel and fail closed on stale or invalid feedback."""

    def __init__(self, args):
        super().__init__('linear_calibration')
        self.args = args
        self.control = WheelBalance(args.target_distance, args.linear_speed)
        self.publisher = self.create_publisher(Twist, args.topic, 10)
        self.create_subscription(JointState, args.joint_topic, self.joints, qos_profile_sensor_data)
        self.create_subscription(String, '/drive_authority/status', self.authority, 10)
        self.enable = self.create_client(SetBool, '/drive_authority/set_enabled')
        self.parameters = self.create_client(GetParameters, args.driver_node.rstrip('/') + '/get_parameters') if args.physical else None
        self.parameter_future = None
        self.geometry = None if args.physical else (args.wheel_radius, 1., 1., ['left_wheel_joint', 'right_wheel_joint'])
        self.velocities = (0., 0.)
        self.latest = None
        self.last_header = None
        self.authority_received = -math.inf
        self.authority_ready = False
        self.baseline = None
        self.state = 'waiting'
        self.started = self.last_tick = time.monotonic()
        self.ready_since = None
        self.stop_since = None
        self.disarm_future = None
        self.disarmed = not args.physical
        self.done = False
        self.failed = False
        self.travel = (0., 0.)
        self.last_progress = self.started
        self.progress = 0.
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(.05, self.update, clock=self.steady_clock)
        self.get_logger().info(f'Encoder-balanced forward target: {args.target_distance:.3f} m; target measured speed {args.linear_speed:.3f} m/s; input command capped at 0.25')

    def authority(self, msg):
        try:
            data = json.loads(msg.data)
            self.authority_ready = (data.get('state') == 'ARMED' and
                                    data.get('mode') == 'calibration' and
                                    data.get('driver_fresh') is True)
            self.authority_received = time.monotonic()
        except (ValueError, TypeError, AttributeError):
            self.authority_ready = False

    def load_geometry(self):
        if self.geometry is not None:
            return
        if self.parameter_future is None:
            if self.parameters.service_is_ready():
                self.parameter_future = self.parameters.call_async(GetParameters.Request(names=[
                    'wheel_radius', 'linear_odom_sign', 'joint_state_left_sign',
                    'joint_state_right_sign', 'joint_names', 'linear_command_sign',
                    'wheel_base']))
            return
        if not self.parameter_future.done():
            return
        try:
            p = self.parameter_future.result().values
            radius, odom_sign, ls, rs = [x.double_value for x in p[:4]]
            names = list(p[4].string_array_value)
            if (not math.isfinite(radius) or radius <= 0 or
                    odom_sign != -1. or any(x not in (-1., 1.) for x in (ls, rs)) or
                    len(names) != 2 or len(set(names)) != 2 or
                    p[5].double_value != -1. or
                    not math.isfinite(p[6].double_value) or p[6].double_value <= 0):
                raise ValueError('Unsupported driver geometry/sign mapping')
            self.control.wheel_base = p[6].double_value
            self.geometry = (radius, odom_sign / ls, odom_sign / rs, names)
            self.get_logger().info(f'Live driver wheel conversion: {self.geometry}')
        except Exception as exc:
            self.finish(f'Driver parameters unavailable or invalid: {exc}', True)

    def joints(self, msg):
        if self.geometry is None:
            return
        try:
            radius, ls, rs, names = self.geometry
            ix = [msg.name.index(n) for n in names]
            values = [msg.position[i] for i in ix]
            header = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            now_ros = self.get_clock().now().nanoseconds * 1e-9
            if (not all(math.isfinite(x) for x in values) or header <= 0 or
                    not -.1 <= now_ros - header <= .3 or
                    (self.last_header is not None and header <= self.last_header)):
                raise ValueError('Invalid, stale or repeated encoder timestamp')
            previous_header = self.last_header
            self.last_header = header
            position = (radius * ls * values[0], radius * rs * values[1])
            if self.latest and max(abs(a-b) for a,b in zip(position, self.latest[1])) > .03:
                raise ValueError('Encoder jump or excessive wheel motion')
            if self.latest is not None:
                dt = header - previous_header
                self.velocities = tuple(.4*(a-b)/dt + .6*v for a,b,v in
                                        zip(position, self.latest[1], self.velocities))
            self.latest = (time.monotonic(), position)
        except (ValueError, IndexError) as exc:
            self.finish(str(exc), True)

    def update(self):
        now = time.monotonic()
        dt = min(.1, now - self.last_tick)
        self.last_tick = now
        if self.state == 'stopping':
            if self.baseline is not None and self.latest is not None:
                self.travel = tuple(a-b for a,b in zip(self.latest[1], self.baseline))
            self.publisher.publish(Twist())
            if self.args.physical and not self.disarmed:
                if self.disarm_future is not None and self.disarm_future.done():
                    try:
                        self.disarmed = self.disarm_future.result().success
                    except Exception:
                        pass
                    self.disarm_future = None
                if not self.disarmed and self.disarm_future is None and self.enable.service_is_ready():
                    self.disarm_future = self.enable.call_async(SetBool.Request(data=False))
            if now - self.stop_since >= (1. if self.disarmed else 3.):
                if not self.disarmed:
                    self.failed = True
                    self.get_logger().error('Drive disarm not acknowledged; use GUI Disarm drive')
                if self.baseline is not None and (abs(self.travel[0]-self.travel[1]) > .02 or max(self.travel) > self.args.target_distance+.03):
                    self.failed = True
                    self.get_logger().error('Final wheel travel outside calibration bounds')
                self.get_logger().info(f'Final encoder travel: left={self.travel[0]:.4f} m right={self.travel[1]:.4f} m; disarm acknowledged={self.disarmed}')
                self.done = True
            return
        self.load_geometry()
        if self.state == 'stopping':
            return
        healthy = (self.latest is not None and now - self.latest[0] <= .3 and
                   self.publisher.get_subscription_count() > 0 and
                   (not self.args.physical or (self.authority_ready and now-self.authority_received <= .5)))
        if self.state == 'waiting':
            self.publisher.publish(Twist())
            if now - self.started > 15.:
                self.finish('Timed out waiting for fresh encoders and armed calibration authority', True)
                return
            if not healthy:
                self.ready_since = None
                return
            if self.ready_since is None:
                self.ready_since = now
                self.baseline = self.latest[1]
                return
            if max(abs(a-b) for a,b in zip(self.latest[1], self.baseline)) > .002:
                self.finish('Wheels moved during settling interval', True)
                return
            if now - self.ready_since < self.args.preroll:
                return
            self.baseline = self.latest[1]
            self.state = 'driving'
            self.started = self.last_progress = now
        if not healthy:
            self.finish('Encoder feedback or calibration authority lost', True)
            return
        self.travel = tuple(a-b for a,b in zip(self.latest[1], self.baseline))
        average = sum(self.travel)/2
        # A moving leader must not reset the watchdog for a stalled follower.
        if min(self.travel) - self.progress >= .002:
            self.progress = min(self.travel)
            self.last_progress = now
        if now-self.started >= self.args.duration:
            self.finish('Maximum driving duration exceeded', True)
            return
        if now-self.last_progress > 5.:
            self.finish('Insufficient forward progress on both wheels for 5 seconds', True)
            return
        try:
            v,w = self.control.command(*self.travel, dt, self.velocities)
        except ValueError as exc:
            self.finish(str(exc), True)
            return
        if average >= self.args.target_distance:
            self.finish('Target average encoder distance reached', False)
            return
        msg = Twist()
        msg.linear.x, msg.angular.z = v,w
        self.publisher.publish(msg)

    def finish(self, reason, failed):
        if self.state == 'stopping':
            return
        self.publisher.publish(Twist())
        self.failed = failed
        self.state = 'stopping'
        self.stop_since = time.monotonic()
        log = self.get_logger().error if failed else self.get_logger().info
        log(f'{reason}; left={self.travel[0]:.4f} m right={self.travel[1]:.4f} m target={self.args.target_distance:.4f} m. Sending zero and disarming physical drive.')


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--linear-speed', type=float, default=.08)
    parser.add_argument('--duration', type=float, default=None)
    parser.add_argument('--target-distance', type=float, default=1.)
    parser.add_argument('--topic', default='/cmd_vel_calibration')
    parser.add_argument('--joint-topic', default='/joint_states')
    parser.add_argument('--driver-node', default='/generic_motor_driver')
    parser.add_argument('--physical', action='store_true')
    parser.add_argument('--wheel-radius', type=float, default=.112, help='Simulation only; physical geometry comes from driver')
    parser.add_argument('--preroll', type=float, default=2.)
    args = parser.parse_args(argv)
    if not math.isfinite(args.target_distance) or not .1 <= args.target_distance <= 5.:
        parser.error('Target distance must be between 0.1 and 5 metres')
    if not math.isfinite(args.linear_speed) or not .02 <= args.linear_speed <= .08:
        parser.error('Forward command must be between 0.02 and 0.08 m/s')
    if args.duration is None:
        args.duration = max(30., args.target_distance/.02*2 + 15.)
    if (not math.isfinite(args.duration) or args.duration <= 0 or
            not math.isfinite(args.preroll) or args.preroll < 0 or
            not math.isfinite(args.wheel_radius) or args.wheel_radius <= 0):
        parser.error('Invalid duration, settling time or wheel radius')
    if args.physical and args.topic != '/cmd_vel_calibration':
        parser.error('Physical calibration must use guarded /cmd_vel_calibration')
    return args


def main(argv=None):
    args = parse_args(argv)
    rclpy.init(args=None, signal_handler_options=SignalHandlerOptions.NO)
    node = LinearCalibration(args)
    interrupted = []
    previous_handlers = {}
    for sig in (signal.SIGINT, signal.SIGTERM):
        previous_handlers[sig] = signal.signal(sig, lambda number, frame: interrupted.append(number))
    try:
        while rclpy.ok() and not node.done:
            if interrupted and node.state != 'stopping':
                node.finish('Interrupted by operator', True)
            rclpy.spin_once(node, timeout_sec=.1)
    except Exception as exc:
        node.finish(f'Calibration exception: {exc}', True)
        deadline = time.monotonic()+3.5
        while rclpy.ok() and not node.done and time.monotonic()<deadline:
            rclpy.spin_once(node, timeout_sec=.05)
    finally:
        if rclpy.ok():
            node.publisher.publish(Twist())
        for sig, handler in previous_handlers.items():
            signal.signal(sig, handler)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 1 if node.failed else 0


if __name__ == '__main__':
    raise SystemExit(main())
