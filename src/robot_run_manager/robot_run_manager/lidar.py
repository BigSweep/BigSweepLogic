"""Nonblocking service-based lidar motor control for the desktop manager."""
import time

from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data
from std_srvs.srv import Empty


class LidarController:
    def __init__(self, node):
        self.start_client = node.create_client(Empty, '/start_motor')
        self.stop_client = node.create_client(Empty, '/stop_motor')
        self.subscription = node.create_subscription(
            LaserScan, '/scan', self._scan, qos_profile_sensor_data)
        self.state = 'OFFLINE'
        self.error = ''
        self.future = None
        self.deadline = 0.0
        self.scans = 0
        self.last_stamp = None
        self.last_scan = 0.0
        self.idle_since = None
        self.demand = False
        self.command = None

    def _scan(self, message):
        stamp = (message.header.stamp.sec, message.header.stamp.nanosec)
        if message.ranges and stamp != self.last_stamp:
            self.last_stamp = stamp
            self.last_scan = time.monotonic()
            if self.state == 'WAKING' and self.future is None:
                self.scans += 1

    def wake(self):
        if self.state in ('AWAKE', 'WAKING', 'STOPPING'):
            return
        self.state = 'WAKING'
        self.error = ''
        self.scans = 0
        self.deadline = time.monotonic() + 15.0
        self.command = 'start'

    def sleep(self):
        if self.future is not None or self.state == 'STOPPING':
            return
        self.state = 'STOPPING'
        self.deadline = time.monotonic() + 4.0
        self.command = 'stop'

    def tick(self, demand, available, idle_timeout=60):
        now = time.monotonic()
        self.demand = demand
        if not available:
            if self.future:
                self.future.cancel()
            self.future = None
            self.command = None
            self.state = 'OFFLINE'
            self.idle_since = None
            return
        if self.state == 'OFFLINE':
            if demand:
                self.wake()
            else:
                self.sleep()
        if self.command:
            client = self.start_client if self.command == 'start' else self.stop_client
            if self.future is None and client.service_is_ready():
                self.future = client.call_async(Empty.Request())
            if self.future is not None and self.future.done():
                try:
                    self.future.result()
                except Exception as exc:
                    self.error = str(exc)
                    self.state = 'FAULT'
                else:
                    if self.command == 'stop':
                        self.state = 'ASLEEP'
                    self.scans = 0
                self.future = None
                self.command = None
            if now >= self.deadline:
                if self.future:
                    self.future.cancel()
                self.future = None
                self.command = None
                self.state = 'FAULT'
                self.error = 'Lidar service timed out'
        if self.state == 'WAKING' and self.command is None:
            if self.scans >= 3:
                self.state = 'AWAKE'
            elif now >= self.deadline:
                self.state = 'FAULT'
                self.error = 'No fresh lidar scans after wake'
        if self.state == 'AWAKE' and now - self.last_scan > 3:
            self.state = 'FAULT'
            self.error = 'Lidar scans stopped'
        if demand:
            self.idle_since = None
            if self.state == 'ASLEEP':
                self.wake()
        elif self.state == 'AWAKE':
            if self.idle_since is None:
                self.idle_since = now
            if now - self.idle_since >= idle_timeout:
                self.sleep()
