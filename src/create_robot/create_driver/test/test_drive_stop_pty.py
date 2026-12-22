"""Full drive stop path on a PTY and private localhost DDS domain only."""
import json
import math
import os
from pathlib import Path
import pty
import re
import select
import signal
import subprocess
import time

# Test observer and PTY children must share the same isolated DDS transport.
os.environ['ROS_LOCALHOST_ONLY'] = '1'
os.environ['RMW_IMPLEMENTATION'] = 'rmw_cyclonedds_cpp'
os.environ.pop('CYCLONEDDS_URI', None)

import pytest
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Twist, TwistStamped
from rcl_interfaces.srv import SetParametersAtomically
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger

PREFIX = Path(get_package_prefix('generic_motor_driver')) / 'lib/generic_motor_driver'


class Rig:
    def __init__(self, directory, authority=True, sim_time=False):
        self.directory = directory
        self.with_authority = authority
        self.domain = 20 + os.getpid() % 50
        self.env = dict(os.environ, ROS_DOMAIN_ID=str(self.domain), ROS_LOCALHOST_ONLY='1',
                        RMW_IMPLEMENTATION='rmw_cyclonedds_cpp')
        self.env.pop('CYCLONEDDS_URI', None)
        self.master, slave = pty.openpty()
        self.port = os.ttyname(slave)
        assert self.port.startswith('/dev/pts/')
        os.close(slave)
        os.set_blocking(self.master, False)
        self.processes, self.logs = [], []
        self.status, self.driver = None, None
        self.wire, self.speeds, self.outputs = b'', [], []
        self.feed_encoders = True
        self.extra_nodes = []
        self.supervisor_heartbeat = None
        self.sim_time = sim_time
        self.advance_clock = True
        self.clock_s = 100.
        self.clock_origin = time.monotonic()
        self.context = Context()
        rclpy.init(context=self.context, domain_id=self.domain)
        self.node = rclpy.create_node('drive_probe' if authority else 'drive_command_authority',
                                     context=self.context,
                                     parameter_overrides=[Parameter('use_sim_time', value=sim_time)])
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.clock = self.node.create_publisher(Clock, '/clock', 1)
        self.node.create_subscription(String, '/drive/status', self.driver_status, 1)
        self.node.create_subscription(String, '/drive_authority/status', self.authority_status, 1)
        self.node.create_subscription(TwistStamped, '/drive/cmd_vel', self.outputs.append, 1)
        self.raw = self.node.create_publisher(Twist, '/cmd_vel_joy', 1)
        self.stamped = None if authority else self.node.create_publisher(TwistStamped, '/drive/cmd_vel', 1)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.stop_pub = self.node.create_publisher(String, '/drive/stop_requests', qos)
        self.stop_sequence = 0
        self.start_driver()
        if authority:
            self.authority = self.start('authority', [str(PREFIX/'drive_command_authority.py')])
        self.wait(lambda: self.driver is not None and self.driver['encoder_fresh'], timeout=8)
        if authority:
            self.wait(lambda: self.status is not None)
        self.run(.3)

    def start(self, name, command):
        log = (self.directory/(name+str(len(self.logs))+'.log')).open('w+')
        self.logs.append(log)
        process = subprocess.Popen(command, env=self.env, stdout=log, stderr=subprocess.STDOUT,
                                   start_new_session=True)
        self.processes.append(process)
        return process

    def start_driver(self):
        if hasattr(self, 'motor'):
            assert self.motor.poll() is not None
            # Keeping a PTY master alive also retains the slave's TIOCEXCL flag
            # after a killed client. Reconnect the fake serial device, preserving
            # the authority process, to test a new driver's session handshake.
            assert self.port.startswith('/dev/pts/')
            os.close(self.master)
            self.master, slave = pty.openpty()
            self.port = os.ttyname(slave)
            os.close(slave)
            os.set_blocking(self.master, False)
            self.wire = b''

        self.motor = self.start('driver', [str(PREFIX/'generic_motor_driver'), '--ros-args',
            '-p', 'dev:='+self.port, '-p', 'publish_tf:=false', '-p', 'base_frame:=base_footprint',
            '-p', 'use_sim_time:='+str(self.sim_time).lower()])

    def driver_status(self, msg):
        self.driver = json.loads(msg.data)

    def authority_status(self, msg):
        self.status = json.loads(msg.data)

    def pump(self):
        if self.supervisor_heartbeat:
            self.supervisor_heartbeat()
        if self.sim_time:
            if self.advance_clock:
                self.clock_s = 100. + time.monotonic() - self.clock_origin
            msg = Clock()
            msg.clock.sec = int(self.clock_s)
            msg.clock.nanosec = int((self.clock_s % 1)*1e9)
            self.clock.publish(msg)
        if self.feed_encoders:
            try:
                os.write(self.master, b'$MAll:1000,-1000,0,0#\r\n')
            except OSError:
                pass
        self.executor.spin_once(timeout_sec=.01)
        try:
            while select.select([self.master], [], [], 0)[0]:
                data = os.read(self.master, 65536)
                if not data:
                    break
                self.wire += data
        except OSError:
            pass
        for match in re.finditer(rb'\$spd:([^#]+)#', self.wire):
            self.speeds.append(tuple(int(v) for v in match.group(1).split(b',')))
        # Keep only the partial last frame, not old commands.
        if b'#' in self.wire:
            self.wire = self.wire.rsplit(b'#', 1)[-1]

    def wait(self, predicate, timeout=5):
        end = time.monotonic()+timeout
        while time.monotonic()<end:
            self.pump()
            if predicate():
                return
        logs=''
        for f in self.logs:
            f.flush();f.seek(0);logs+=f.read()[-2500:]
        pytest.fail('PTY timeout; status='+str(self.status)+' driver='+str(self.driver)+'\n'+logs)

    def run(self, duration, send=None):
        end = time.monotonic()+duration
        while time.monotonic()<end:
            if send:
                send()
            self.pump()

    def call(self, service_type, name, request):
        client = self.node.create_client(service_type, name)
        self.wait(client.service_is_ready)
        future = client.call_async(request)
        self.wait(future.done)
        response = future.result()
        self.node.destroy_client(client)
        return response

    def request_stop(self, asserted):
        self.stop_sequence += 1
        self.stop_pub.publish(String(data=json.dumps({'source': 'pty-test-source',
            'sequence': self.stop_sequence, 'asserted': asserted})))

    def reset(self):
        self.request_stop(False)
        self.run(.1)
        path = '/drive_authority/reset' if self.with_authority else '/generic_motor_driver/reset_stop'
        result = self.call(Trigger, path, Trigger.Request())
        assert result.success, result.message
        if self.with_authority:
            self.wait(lambda: self.status['state']=='DISARMED')
            result = self.call(SetBool, '/drive_authority/set_enabled', SetBool.Request(data=True))
            assert result.success, result.message
            self.wait(lambda: self.status['state']=='ARMED')
        else:
            self.wait(lambda: not self.driver['latched'])

    def send(self, value=.1):
        msg = Twist()
        msg.linear.x = value
        if self.with_authority:
            self.raw.publish(msg)
        else:
            stamped = TwistStamped()
            stamped.header.stamp = self.node.get_clock().now().to_msg()
            if self.sim_time:
                stamped.header.stamp.sec = int(self.clock_s)
                stamped.header.stamp.nanosec = int((self.clock_s % 1)*1e9)
            stamped.header.frame_id = 'base_footprint'
            stamped.twist = msg
            self.stamped.publish(stamped)

    def moving(self):
        self.run(.4, self.send)
        assert any(any(v != 0 for v in speed) for speed in self.speeds[-5:]), self.driver

    def stopped(self):
        self.wait(lambda: len(self.speeds)>=3 and all(v == (0,0,0,0) for v in self.speeds[-3:]))

    def close(self):
        for p in reversed(self.processes):
            if p.poll() is None:
                try:
                    os.killpg(p.pid, signal.SIGCONT)
                    os.killpg(p.pid, signal.SIGINT)
                    p.wait(timeout=4)
                except (ProcessLookupError, subprocess.TimeoutExpired):
                    if p.poll() is None:
                        os.killpg(p.pid, signal.SIGKILL);p.wait()
        self.executor.shutdown()
        for extra in self.extra_nodes:
            extra.destroy_node()
        self.node.destroy_node()
        rclpy.shutdown(context=self.context)
        os.close(self.master)
        for f in self.logs:
            f.close()


@pytest.fixture
def rig(tmp_path, request):
    config = getattr(request, 'param', {})
    fixture = Rig.__new__(Rig)
    try:
        fixture.__init__(tmp_path, **config)
        yield fixture
    finally:
        fixture.close()


def test_startup_stop_and_no_motion_replay_after_reset(rig):
    rig.run(.3, rig.send)
    assert not any(any(speed) for speed in rig.speeds)
    rig.reset();rig.moving()
    rig.request_stop(True)
    rig.wait(lambda: rig.status['state']=='LATCHED')
    rig.run(.3, rig.send);rig.stopped()
    rig.reset()
    rig.run(.3)
    assert all(speed==(0,0,0,0) for speed in rig.speeds[-3:])
    rig.moving()


def test_encoder_loss_latches_and_does_not_resume_when_feedback_returns(rig):
    rig.reset();rig.moving()
    rig.feed_encoders = False
    rig.wait(lambda: rig.driver['latched'])
    rig.stopped()
    rig.feed_encoders = True
    rig.run(.4, rig.send)
    assert rig.status['state']=='LATCHED'
    assert all(speed==(0,0,0,0) for speed in rig.speeds[-3:])


def test_authority_process_death_stops_driver(rig):
    rig.reset();rig.moving()
    os.killpg(rig.authority.pid, signal.SIGKILL)
    rig.authority.wait()
    rig.wait(lambda: rig.driver['latched'])
    rig.stopped()


def test_driver_restart_requires_new_reset_and_arm(rig):
    rig.reset();rig.moving()
    old_session=rig.driver['session']
    os.killpg(rig.motor.pid, signal.SIGKILL);rig.motor.wait()
    rig.run(.5)
    assert rig.status['state']=='LATCHED'
    rig.start_driver()
    rig.wait(lambda: rig.driver['session']!=old_session)
    rig.run(.3, rig.send)
    rig.stopped()
    assert rig.status['state']=='LATCHED'


def test_competing_guarded_publisher_stops_the_pipeline(rig):
    rig.reset();rig.moving()
    other=rig.node.create_publisher(TwistStamped, '/drive/cmd_vel', 1)
    rig.wait(lambda: rig.driver['latched'] and rig.status['state']=='LATCHED')
    rig.stopped()
    rig.node.destroy_publisher(other)


@pytest.mark.parametrize('rig', [{'authority': False}], indirect=True)
@pytest.mark.parametrize('invalid', [float('nan'), float('inf'), -float('inf')])
def test_invalid_driver_commands_never_saturate_motors(rig, invalid):
    rig.reset();rig.moving()
    rig.send(invalid)
    rig.wait(lambda: rig.driver['latched'])
    rig.stopped()
    assert 'invalid command' in rig.driver['reason']


@pytest.mark.parametrize('rig', [{'authority': False, 'sim_time': True}], indirect=True)
def test_driver_timeout_still_runs_when_ros_clock_is_paused(rig):
    rig.reset();rig.moving()
    rig.advance_clock=False
    rig.wait(lambda: rig.driver['latched'])
    rig.stopped()
    assert rig.driver['reason']=='command timeout'


def test_driver_hang_revokes_authority_and_resume_cannot_replay(rig):
    rig.reset();rig.moving()
    os.killpg(rig.motor.pid, signal.SIGSTOP)
    rig.run(.5)
    assert rig.status['state']=='LATCHED'
    assert rig.outputs[-1].twist.linear.x==0.
    # No host-side code can send a serial stop while this process is suspended.
    os.killpg(rig.motor.pid, signal.SIGCONT)
    rig.wait(lambda: rig.driver['latched'])
    rig.stopped()


def test_legacy_direct_cmd_vel_cannot_bypass_authority(rig):
    rig.reset()
    legacy = rig.node.create_publisher(Twist, '/cmd_vel', 1)
    msg = Twist();msg.linear.x = .5
    rig.run(.4, lambda: legacy.publish(msg))
    assert all(speed == (0,0,0,0) for speed in rig.speeds[-5:])
    rig.moving()  # Positive control: the permitted joystick path still works.


def test_stop_wins_over_an_inflight_reset_acknowledgement(rig):
    client = rig.node.create_client(Trigger, '/drive_authority/reset')
    rig.wait(client.service_is_ready)
    future = client.call_async(Trigger.Request())
    rig.request_stop(True)
    rig.wait(future.done)
    rig.run(.4, rig.send)
    assert rig.status['state'] == 'LATCHED'
    rig.stopped()
    result = rig.call(SetBool, '/drive_authority/set_enabled', SetBool.Request(data=True))
    assert not result.success
    rig.node.destroy_client(client)


@pytest.mark.parametrize('rig', [{'authority': False}], indirect=True)
@pytest.mark.parametrize('bad', ['old_stamp', 'wrong_frame'])
def test_invalid_stamped_command_stops_driver(rig, bad):
    rig.reset();rig.moving()
    msg = TwistStamped()
    msg.header.stamp = rig.node.get_clock().now().to_msg()
    msg.header.frame_id = 'base_footprint'
    msg.twist.linear.x = .1
    if bad == 'old_stamp':
        msg.header.stamp.sec -= 5
    else:
        msg.header.frame_id = 'unknown_frame'
    rig.stamped.publish(msg)
    rig.wait(lambda: rig.driver['latched'])
    rig.stopped()


def test_live_asserted_stop_blocks_reset_until_its_source_releases(rig):
    rig.reset();rig.moving()
    rig.request_stop(True)
    rig.wait(lambda: rig.status['state']=='LATCHED')
    result=rig.call(Trigger, '/drive_authority/reset', Trigger.Request())
    assert not result.success
    rig.reset()  # Explicitly releases this source, resets, then separately arms.
    rig.moving()


@pytest.mark.parametrize('failure', ['silence', 'restart'])
def test_autonomy_requires_a_live_supervisor_even_if_command_source_keeps_running(rig,failure):
    rig.reset()
    rig.call(SetBool, '/drive_authority/set_enabled', SetBool.Request(data=False))
    result=rig.call(SetParametersAtomically, '/drive_command_authority/set_parameters_atomically',
        SetParametersAtomically.Request(parameters=[Parameter('mode',value='autonomy').to_parameter_msg()]))
    assert result.result.successful
    assert not rig.call(SetBool, '/drive_authority/set_enabled', SetBool.Request(data=True)).success
    supervisor=rclpy.create_node('exploration_supervisor',context=rig.context)
    rig.extra_nodes.append(supervisor)
    rig.executor.add_node(supervisor)
    publisher=supervisor.create_publisher(String,'/exploration_supervisor/status',1)
    message=String(data=json.dumps({'session':'supervisor-1','enabled':True,'paused':False,'emergency_stopped':False}))
    rig.supervisor_heartbeat=lambda: publisher.publish(message)
    rig.run(.3)
    assert rig.call(SetBool, '/drive_authority/set_enabled', SetBool.Request(data=True)).success
    rig.moving()
    if failure == 'silence':
        rig.supervisor_heartbeat=None
        rig.run(1.3,rig.send)
    else:
        message.data=json.dumps({'session':'supervisor-2','enabled':True,'paused':False,'emergency_stopped':False})
        rig.run(.4,rig.send)
    assert rig.status['state']=='LATCHED'
    rig.stopped()


def test_legacy_stop_output_publisher_prevents_reset(rig):
    rig.reset();rig.moving()
    other=rig.node.create_publisher(Bool,'/drive/emergency_stop',1)
    other.publish(Bool(data=True))
    rig.wait(lambda:rig.status['state']=='LATCHED')
    assert not rig.call(Trigger,'/drive_authority/reset',Trigger.Request()).success
    rig.stopped()
    rig.node.destroy_publisher(other)


def test_duplicate_active_input_publishers_cannot_interleave_commands(rig):
    rig.reset();rig.moving()
    competing=rig.node.create_publisher(Twist,'/cmd_vel_joy',1)
    rig.run(.4,rig.send)
    assert rig.status['state']=='LATCHED'
    rig.stopped()
    rig.node.destroy_publisher(competing)


def test_restored_manual_range_reaches_wire_and_stop_still_wins(rig):
    rig.reset()
    rig.run(.6, lambda: rig.send(1.))
    assert any(abs(msg.twist.linear.x - 1.) < 1e-9 for msg in rig.outputs[-20:])
    # Existing driver wheel cap is 980 mm/s even for full manual requests.
    assert any(abs(speed[0]) == 980 and abs(speed[1]) == 980
               for speed in rig.speeds[-10:])
    rig.request_stop(True)
    rig.wait(lambda: rig.status['state'] == 'LATCHED')
    rig.run(.3, lambda: rig.send(1.))
    rig.stopped()
