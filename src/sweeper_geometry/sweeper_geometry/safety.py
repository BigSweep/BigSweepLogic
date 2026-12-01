"""Independent gate and timestamp guards, usable without ROS or a robot."""
from dataclasses import dataclass
import math

from .geometry import Envelope, swept_clear


@dataclass
class Freshness:
    max_age: float = 0.3
    future_tolerance: float = 0.02
    stamp: float = None
    receipt: float = None
    valid: bool = False

    def accept(self, stamp, ros_now, monotonic_now):
        if (not all(math.isfinite(x) for x in (stamp, ros_now, monotonic_now))
                or stamp <= 0 or not -self.future_tolerance <= ros_now - stamp <= self.max_age
                or (self.stamp is not None and stamp <= self.stamp)):
            self.valid = False
            return False
        self.stamp, self.receipt, self.valid = stamp, monotonic_now, True
        return True

    def current(self, ros_now, monotonic_now):
        return (self.valid and self.receipt is not None and self.stamp is not None
                and 0 <= monotonic_now - self.receipt <= self.max_age
                and -self.future_tolerance <= ros_now - self.stamp <= self.max_age)


class VelocityGate:
    def __init__(self, envelope=Envelope(), max_v=0.25, max_w=0.35, timeout=0.2):
        self.envelope = envelope
        self.max_v, self.max_w, self.timeout = max_v, max_w, timeout
        self.armed = False
        self.latched = False
        self.reason = 'disarmed'
        self.epoch = math.inf
        self.command = None

    def halt(self, reason):
        self.latched, self.armed = True, False
        self.command = None
        self.reason = reason

    def reset(self, healthy, stationary):
        self.armed = False
        self.command = None
        self.epoch = math.inf
        if not healthy or not stationary:
            self.reason = 'reset requires fresh sensors and observed stationarity'
            return False
        self.latched = False
        self.reason = 'reset; arm and issue a new command'
        return True

    def arm(self, healthy, stationary, now):
        self.command = None
        if self.latched or not healthy or not stationary:
            self.reason = 'arm requires reset, healthy sensors and observed stationarity'
            return False
        self.armed, self.epoch = True, now
        self.reason = 'armed; waiting for new command'
        return True

    def disarm(self):
        self.armed = False
        self.command = None
        self.reason = 'disarmed'

    def receive(self, v, w, receipt, stamp, ros_now):
        if not self.armed:
            return
        if (not all(math.isfinite(x) for x in (v, w, receipt, stamp, ros_now))
                or v < 0 or abs(v) > self.max_v or abs(w) > self.max_w
                or stamp <= 0 or not -0.02 <= ros_now - stamp <= self.timeout):
            self.halt('invalid, stale or out-of-envelope command')
            return
        if receipt < self.epoch:
            return
        self.command = (v, w, receipt)

    def tick(self, points, healthy, now):
        if not self.armed:
            return 0.0, 0.0
        if not healthy:
            self.halt('sensor/TF/odometry freshness lost')
            return 0.0, 0.0
        if self.command is None:
            return 0.0, 0.0
        v, w, receipt = self.command
        if not 0 <= now - receipt <= self.timeout:
            self.halt('command timeout')
            return 0.0, 0.0
        if not swept_clear(points, v, w, self.envelope):
            self.halt('swept footprint is occupied')
            return 0.0, 0.0
        self.reason = 'permitted'
        return v, w
