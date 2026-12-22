#!/usr/bin/env python3
"""Single drive command selector and latched operator stop; no collision-safety claim."""
import json
import math
import time

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from rcl_interfaces.msg import SetParametersResult
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger


MODES = {
    'manual': {'joystick'},
    'navigation': {'joystick', 'behavior', 'navigation'},
    'wall': {'joystick', 'wall'},
    'autonomy': {'joystick', 'behavior', 'wall', 'navigation'},
    'calibration': {'calibration'},
}
SOURCES = {
    'joystick': ('/cmd_vel_joy', 100),
    'calibration': ('/cmd_vel_calibration', 80),
    'behavior': ('/cmd_vel_behaviors', 50),
    'wall': ('/cmd_vel_opencv_mapping', 20),
    'navigation': ('/cmd_vel_navigation', 10),
}


def valid_twist(message):
    values = (message.linear.x, message.linear.y, message.linear.z,
              message.angular.x, message.angular.y, message.angular.z)
    return (all(math.isfinite(v) for v in values) and
            all(v == 0. for v in (message.linear.y, message.linear.z,
                                  message.angular.x, message.angular.y)))


def limited_output(message, source):
    """Match configured joystick range; retain commissioning caps for other sources."""
    output = Twist()
    if not valid_twist(message):
        return output
    # Joystick defaults: 1.0 m/s normal, 1.5 m/s turbo, 2.5 rad/s yaw.
    # Driver retains its per-wheel speed cap. These are command ranges, not
    # physically qualified stopping limits; do not compensate for under-speed here.
    linear_limit, angular_limit = (1.5, 2.5) if source == 'joystick' else (.25, .35)
    output.linear.x = max(-linear_limit, min(linear_limit, message.linear.x))
    output.angular.z = max(-angular_limit, min(angular_limit, message.angular.z))
    return output


class AuthorityState:
    """Pure selection/stop state; source timeouts use monotonic receipt time."""

    def __init__(self, mode='manual', timeout=.2):
        if mode not in MODES or not math.isfinite(timeout) or timeout <= 0:
            raise ValueError('Invalid drive mode or timeout')
        self.mode, self.timeout = mode, timeout
        self.armed = False
        self.latched = True
        self.reason = 'startup: reset then arm required'
        self.inputs = {}
        self.source = None
        self.moving = False

    def clear(self):
        self.inputs.clear()
        self.source = None
        self.moving = False

    def stop(self, reason):
        self.armed = False
        self.latched = True
        self.reason = reason
        self.clear()

    def reset(self):
        self.latched = False
        self.armed = False
        self.reason = 'reset: disarmed'
        self.clear()

    def arm(self):
        if self.latched:
            return False
        self.clear()
        self.armed = True
        self.reason = 'armed: waiting for new input'
        return True

    def disarm(self):
        self.armed = False
        self.reason = 'operator disarmed'
        self.clear()

    def accept(self, source, message, now):
        if not valid_twist(message):
            self.stop('invalid ' + source + ' command')
            return
        if self.armed and source in MODES[self.mode]:
            self.inputs[source] = (message, now)

    def selected(self, now):
        if not self.armed or self.latched:
            return Twist()
        if self.source and self.moving:
            previous = self.inputs.get(self.source)
            if previous is None or not 0 <= now - previous[1] <= self.timeout:
                self.stop('motion source timed out')
                return Twist()
        candidates = [name for name, (_, receipt) in self.inputs.items()
                      if name in MODES[self.mode] and 0 <= now - receipt <= self.timeout]
        if not candidates:
            self.source = None
            self.moving = False
            return Twist()
        self.source = max(candidates, key=lambda name: SOURCES[name][1])
        output = self.inputs[self.source][0]
        self.moving = output.linear.x != 0 or output.angular.z != 0
        self.reason = 'armed: ' + self.source
        return output


class DriveCommandAuthority(Node):
    """Own /drive/cmd_vel; require driver acknowledgement before reset/arm."""

    def __init__(self):
        super().__init__('drive_command_authority')
        self.declare_parameter('mode', 'manual')
        self.declare_parameter('command_frame', 'base_footprint')
        self.state = AuthorityState(self.get_parameter('mode').value)
        self.frame = self.get_parameter('command_frame').value
        self.driver = None
        self.driver_received = -math.inf
        self.supervisor = None
        self.supervisor_received = -math.inf
        self.accepted_driver = None
        self.operation = 0
        self.pending = None
        self.reset_wait = None
        self.stop_asserted = False
        self.external_stops = {}
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.output = self.create_publisher(TwistStamped, '/drive/cmd_vel', 1)
        stop_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.stop_pub = self.create_publisher(Bool, '/drive/emergency_stop', stop_qos)
        self.create_subscription(String, '/drive/stop_requests', self.on_stop_request, stop_qos)
        self.create_subscription(String, '/drive/status', self.on_driver, 1)
        self.create_subscription(String, '/exploration_supervisor/status', self.on_supervisor, 1)
        self.status_pub = self.create_publisher(String, '/drive_authority/status', 1)
        self.reset_client = self.create_client(Trigger, '/generic_motor_driver/reset_stop')
        self.create_service(Trigger, '/drive_authority/reset', self.reset_request)
        self.create_service(SetBool, '/drive_authority/set_enabled', self.enable_request)
        self.create_service(Trigger, '/drive_authority/stop', self.stop_request)
        for source, (topic, _) in SOURCES.items():
            self.create_subscription(Twist, topic, lambda msg, name=source: self.on_input(name, msg), 1)
        self.add_on_set_parameters_callback(self.parameters)
        self.create_timer(.02, self.tick, clock=self.steady)

    def parameters(self, parameters):
        # Validate the entire transaction before changing any local selection state.
        for p in parameters:
            if p.name == 'mode':
                if (not isinstance(p.value, str) or p.value not in MODES or
                        self.state.armed or self.pending or self.reset_wait):
                    return SetParametersResult(successful=False, reason='Disarm before choosing a valid mode')
            elif p.name == 'command_frame' and p.value != self.frame:
                return SetParametersResult(successful=False, reason='Command frame requires a restart')
        for p in parameters:
            if p.name == 'mode':
                self.state.mode = p.value
                self.state.clear()
        return SetParametersResult(successful=True)

    def signal_stop(self, reason):
        self.operation += 1
        self.pending = self.reset_wait = None
        self.accepted_driver = None
        self.state.stop(reason)
        if not self.stop_asserted:
            self.stop_asserted = True
            self.stop_pub.publish(Bool(data=True))

    def on_stop_request(self, msg):
        try:
            request = json.loads(msg.data)
            source, sequence, asserted = request['source'], request['sequence'], request['asserted']
            if (not isinstance(source, str) or not source or len(source) > 128 or
                    type(sequence) is not int or sequence < 0 or type(asserted) is not bool):
                raise ValueError('Invalid stop request')
        except (ValueError, KeyError, TypeError):
            self.signal_stop('invalid stop request')
            return
        old = self.external_stops.get(source)
        if old is not None and sequence <= old['sequence']:
            return
        self.external_stops[source] = {'sequence': sequence, 'asserted': asserted,
                                       'receipt': time.monotonic()}
        if asserted:
            self.signal_stop('external stop asserted')

    def external_stop_asserted(self):
        now = time.monotonic()
        # Stop sources repeat until acknowledged/released. Silence never auto-
        # clears the drive latch. Explicit stationary reset may acknowledge a
        # source that has disappeared for >2 seconds; returning true stops again.
        return any(v['asserted'] and now - v['receipt'] <= 2.
                   for v in self.external_stops.values())

    def stop_output_owned(self):
        owners = self.get_publishers_info_by_topic('/drive/emergency_stop')
        return len(owners) == 1 and owners[0].node_name == self.get_name()

    def on_input(self, source, msg):
        if self.state.armed and source in MODES[self.state.mode]:
            owners = self.get_publishers_info_by_topic(SOURCES[source][0])
            if len(owners) > 1:
                self.signal_stop('multiple publishers for ' + source)
                return
            if not owners:
                return  # Discovery has not resolved this input; do not accept it.
        self.state.accept(source, msg, time.monotonic())
        if self.state.latched and not self.stop_asserted:
            self.signal_stop(self.state.reason)

    def on_driver(self, msg):
        try:
            data = json.loads(msg.data)
            if (not isinstance(data.get('session'), str) or
                    type(data.get('generation')) is not int or
                    any(type(data.get(k)) is not bool for k in ('latched', 'encoder_fresh', 'stationary'))):
                raise ValueError('Invalid driver state')
        except (ValueError, TypeError, AttributeError):
            self.signal_stop('invalid driver status')
            return
        self.driver, self.driver_received = data, time.monotonic()
        identity = (data['session'], data['generation'])
        if self.accepted_driver is not None and (identity != self.accepted_driver or data['latched']):
            self.signal_stop('driver restarted or stopped: ' + str(data.get('reason', 'unknown')))
        if self.reset_wait is not None:
            expected, deadline = self.reset_wait
            if time.monotonic() > deadline or identity != expected:
                self.signal_stop('driver reset generation changed or acknowledgement expired')
            elif not data['latched'] and data['encoder_fresh'] and data['stationary']:
                self.reset_wait = None
                self.accepted_driver = identity
                self.state.reset()

    def on_supervisor(self, msg):
        try:
            data = json.loads(msg.data)
            if (not isinstance(data.get('session'), str) or not data['session'] or
                    any(type(data.get(k)) is not bool for k in ('enabled', 'paused', 'emergency_stopped'))):
                raise ValueError('Invalid exploration state')
        except (ValueError, TypeError, AttributeError):
            if self.state.mode == 'autonomy':
                self.signal_stop('invalid exploration supervisor state')
            return
        if (self.supervisor is not None and data['session'] != self.supervisor['session'] and
                self.state.mode == 'autonomy'):
            self.signal_stop('exploration supervisor restarted')
        self.supervisor = data
        self.supervisor_received = time.monotonic()

    def supervisor_ready(self):
        if self.state.mode != 'autonomy':
            return True
        data = self.supervisor
        endpoints = self.get_publishers_info_by_topic('/exploration_supervisor/status')
        return (data is not None and time.monotonic() - self.supervisor_received <= 1.0 and
                data['enabled'] and not data['paused'] and not data['emergency_stopped'] and
                len(endpoints) == 1 and endpoints[0].node_name == 'exploration_supervisor')

    def available(self):
        owners = self.get_publishers_info_by_topic('/drive/status')
        return (self.driver is not None and time.monotonic() - self.driver_received <= .3 and
                self.driver['encoder_fresh'] and len(owners) == 1 and
                owners[0].node_name == 'generic_motor_driver')

    def reset_request(self, request, response):
        if (self.state.armed or self.pending or self.reset_wait or self.external_stop_asserted() or not self.stop_output_owned() or not self.available() or
                not self.driver['stationary'] or not self.reset_client.service_is_ready()):
            response.success = False
            response.message = 'Disarm; clear all live stop sources; require a fresh stationary driver and no pending reset'
            return response
        self.operation += 1
        token = self.operation
        expected = (self.driver['session'], self.driver['generation'])
        self.state.stop('reset pending: remains disarmed')
        self.stop_asserted = False
        self.stop_pub.publish(Bool(data=False))
        future = self.reset_client.call_async(Trigger.Request())
        self.pending = (token, time.monotonic() + 2.)

        def finished(result):
            if self.pending is None or self.pending[0] != token or token != self.operation:
                return
            self.pending = None
            try:
                ok = result.result().success
            except Exception:
                ok = False
            if not ok:
                self.signal_stop('driver refused reset')
            else:
                self.reset_wait = (expected, time.monotonic() + 1.)
        future.add_done_callback(finished)
        response.success = True
        response.message = 'Reset requested; wait for DISARMED status, then arm explicitly'
        return response

    def enable_request(self, request, response):
        if not request.data:
            self.operation += 1
            self.pending = self.reset_wait = None
            self.state.disarm()
            response.success = True
            response.message = 'disarmed; commands discarded'
        elif (not self.available() or not self.supervisor_ready() or not self.driver['stationary'] or self.driver['latched'] or
              self.accepted_driver != (self.driver['session'], self.driver['generation']) or
              self.pending or self.reset_wait):
            response.success = False
            response.message = 'Reset and fresh stationary driver required; autonomy also requires a healthy exploration supervisor'
        else:
            response.success = self.state.arm()
            response.message = self.state.reason
        return response

    def stop_request(self, request, response):
        self.signal_stop('operator stop')
        response.success, response.message = True, 'stop latched'
        return response

    def tick(self):
        now = time.monotonic()
        if self.pending and now > self.pending[1]:
            self.signal_stop('driver reset timed out')
        if self.reset_wait and now > self.reset_wait[1]:
            self.signal_stop('driver reset acknowledgement timed out')
        if self.state.armed and not self.available():
            self.signal_stop('driver feedback unavailable')
        if self.state.armed and not self.supervisor_ready():
            self.signal_stop('exploration supervisor unavailable or stopped')
        owners = self.get_publishers_info_by_topic('/drive/cmd_vel')
        if (len(owners) != 1 or owners[0].node_name != self.get_name() or
                not self.stop_output_owned()):
            self.signal_stop('command or stop-output ownership conflict')
        message = self.state.selected(now)
        if self.state.latched and not self.stop_asserted and not self.pending and not self.reset_wait:
            self.signal_stop(self.state.reason)
        output = TwistStamped()
        output.header.stamp = self.get_clock().now().to_msg()
        output.header.frame_id = self.frame
        output.twist = limited_output(message, self.state.source)
        self.output.publish(output)
        status = {'state': 'LATCHED' if self.state.latched else 'ARMED' if self.state.armed else 'DISARMED',
                  'mode': self.state.mode, 'source': self.state.source, 'reason': self.state.reason,
                  'reset_pending': bool(self.pending or self.reset_wait),
                  'external_stop_asserted': self.external_stop_asserted(),
                  'stop_sources': [name for name, value in self.external_stops.items() if value['asserted']],
                  'driver_fresh': self.available()}
        self.status_pub.publish(String(data=json.dumps(status)))


def main(args=None):
    rclpy.init(args=args)
    node = DriveCommandAuthority()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.signal_stop('authority shutting down')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
