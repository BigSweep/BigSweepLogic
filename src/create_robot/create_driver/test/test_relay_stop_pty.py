"""Relay host lease/latch checks against a PTY; no board is opened or flashed."""
import os
from pathlib import Path
import pty
import select
import signal
import subprocess
import time

os.environ['ROS_LOCALHOST_ONLY'] = '1'
os.environ['RMW_IMPLEMENTATION'] = 'rmw_cyclonedds_cpp'
os.environ.pop('CYCLONEDDS_URI', None)

from ament_index_python.packages import get_package_prefix
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger


def test_relay_requires_new_firmware_reset_and_stop_cannot_be_bypassed(tmp_path):
    master, slave = pty.openpty()
    port = os.ttyname(slave)
    assert port.startswith('/dev/pts/')
    os.set_blocking(master, False)
    os.close(slave)
    domain = 70 + os.getpid() % 10
    env = dict(os.environ, ROS_DOMAIN_ID=str(domain), ROS_LOCALHOST_ONLY='1')
    log = (tmp_path/'relay.log').open('w+')
    executable = Path(get_package_prefix('generic_motor_driver'))/'lib/generic_motor_driver/relay_controller'
    process = subprocess.Popen([str(executable), '--ros-args', '-p', 'dev:='+port,
                                '-p', 'publish_imu:=false'], env=env, stdout=log,
                               stderr=subprocess.STDOUT, start_new_session=True)
    context = Context()
    rclpy.init(context=context, domain_id=domain)
    node = rclpy.create_node('relay_probe', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    on = node.create_publisher(Bool, '/relay1', 1)
    raw = node.create_publisher(String, '/relay_command', 1)
    stop = node.create_publisher(Bool, '/drive/emergency_stop',
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    client = node.create_client(Trigger, '/relay_controller/reset_stop')
    commands = []
    capability = False
    wire = b''

    def pump():
        nonlocal wire
        if capability:
            try:os.write(master, b'RELAY_WATCHDOG_READY:500:RESET\n')
            except OSError:pass
        executor.spin_once(timeout_sec=.02)
        try:
            while select.select([master], [], [], 0)[0]:
                wire += os.read(master, 65536)
        except OSError:pass
        while b'\n' in wire:
            line, wire = wire.split(b'\n', 1)
            commands.append(line.decode(errors='replace').strip())

    def wait(predicate, seconds=5):
        end = time.monotonic()+seconds
        while time.monotonic()<end:
            pump()
            if predicate():return
        log.flush();log.seek(0)
        raise AssertionError('Relay PTY timeout: '+log.read())

    def reset():
        future = client.call_async(Trigger.Request())
        wait(future.done)
        return future.result()

    try:
        wait(client.service_is_ready, 7)
        assert not reset().success  # Legacy/unverified firmware remains disabled.
        on.publish(Bool(data=True))
        for _ in range(10):pump()
        assert 'RELAY1_ON' not in commands
        capability = True
        # Wait until a capability response has been processed, then reset explicitly.
        for _ in range(20):pump()
        assert reset().success
        wait(lambda: 'RESET_LEASE' in commands)
        on.publish(Bool(data=True))
        wait(lambda: 'RELAY1_ON' in commands)
        wait(lambda: commands.count('HEARTBEAT') >= 2)
        before = len(commands)
        stop.publish(Bool(data=True))
        wait(lambda: 'ALL_OFF' in commands[before:])
        before = len(commands)
        for _ in range(15):
            on.publish(Bool(data=True))
            raw.publish(String(data='ALL_ON'))
            pump()
        assert 'RELAY1_ON' not in commands[before:]
        assert 'ALL_ON' not in commands[before:]
        assert 'HEARTBEAT' not in commands[before:]
    finally:
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:process.wait(timeout=4)
            except subprocess.TimeoutExpired:os.killpg(process.pid, signal.SIGKILL);process.wait()
        executor.shutdown();node.destroy_node();rclpy.shutdown(context=context)
        os.close(master);log.close()
