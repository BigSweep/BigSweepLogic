"""Deterministic, bounded planar geometry. No ROS context or hardware access."""
from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class Envelope:
    front: float = 1.05
    rear: float = -0.26
    left: float = 0.35
    right: float = -0.45

    @property
    def radius(self):
        return max(math.hypot(x, y) for x in (self.front, self.rear)
                   for y in (self.left, self.right))


@dataclass(frozen=True)
class Wall:
    y: float
    heading: float
    span: float
    residual: float
    points: int


def scan_points(ranges, angle_min, angle_increment, range_min, range_max,
                xy_yaw=(0.0, 0.0, 0.0)):
    """Require observations in every 45-degree sector for swept-body checking.

    +inf/no-return is unknown, not evidence of free space. This deliberately
    holds in featureless/open areas until a different sensor contract is tested.
    """
    r = np.asarray(ranges, dtype=float)
    if (not 16 <= len(r) <= 4096 or not all(math.isfinite(x) for x in (
            angle_min, angle_increment, range_min, range_max, *xy_yaw))
            or angle_increment == 0 or not 0 <= range_min < range_max):
        raise ValueError('invalid scan layout')
    angles = angle_min + np.arange(len(r)) * angle_increment
    valid = np.isfinite(r) & (r >= max(0.05, range_min)) & (r <= range_max)
    wrapped = (angles + math.pi) % (2 * math.pi) - math.pi
    for lo in np.arange(-math.pi, math.pi, math.pi / 4):
        sector = (wrapped >= lo) & (wrapped < lo + math.pi / 4)
        count = np.count_nonzero(sector)
        if count < 2 or np.count_nonzero(valid & sector) < max(2, 0.5 * count):
            raise ValueError('insufficient observed angular coverage')
    x, y = r[valid] * np.cos(angles[valid]), r[valid] * np.sin(angles[valid])
    tx, ty, yaw = xy_yaw
    return np.column_stack((tx + x * math.cos(yaw) - y * math.sin(yaw),
                            ty + x * math.sin(yaw) + y * math.cos(yaw)))


def fit_wall(points, side, min_span=0.7, max_residual=0.08):
    """Iteratively reject residual outliers from a bounded side ROI."""
    points = np.asarray(points)
    mask = ((points[:, 0] >= -0.2) & (points[:, 0] <= 3.0)
            & (side * points[:, 1] >= 0.5) & (side * points[:, 1] <= 4.0))
    sample = points[mask]
    if len(sample) < 8:
        return None
    # Median initial offset limits influence of a second wall through a doorway.
    sample = sample[np.abs(sample[:, 1] - np.median(sample[:, 1])) < 0.8]
    for _ in range(3):
        if len(sample) < 8:
            return None
        center = sample.mean(axis=0)
        _, vectors = np.linalg.eigh((sample - center).T @ (sample - center))
        direction = vectors[:, -1]
        if direction[0] < 0:
            direction = -direction
        normal = np.array([-direction[1], direction[0]])
        residuals = np.abs((sample - center) @ normal)
        keep = residuals <= max_residual
        if keep.all():
            break
        sample = sample[keep]
    if len(sample) < 8:
        return None
    # Refit once after the final rejection; every returned metric describes
    # the same accepted point set.
    center = sample.mean(axis=0)
    _, vectors = np.linalg.eigh((sample - center).T @ (sample - center))
    direction = vectors[:, -1]
    if direction[0] < 0:
        direction = -direction
    heading = math.atan2(direction[1], direction[0])
    span = float(np.ptp(sample @ direction))
    residual = float(np.sqrt(np.mean(((sample - center) @
                                     np.array([-direction[1], direction[0]])) ** 2)))
    if span < min_span or abs(heading) > 0.6 or residual > max_residual:
        return None
    return Wall(float(center[1] - center[0] * math.tan(heading)),
                heading, span, residual, len(sample))


def wall_gap(wall, side, envelope=Envelope()):
    nx, ny = -math.sin(wall.heading), math.cos(wall.heading)
    projections = [nx*x + ny*y for x in (envelope.front, envelope.rear)
                   for y in (envelope.left, envelope.right)]
    boundary = ny * wall.y
    return boundary - max(projections) if side > 0 else min(projections) - boundary


def front_clearance(points, envelope=Envelope(), margin=0.10):
    band = ((points[:, 1] >= envelope.right - margin)
            & (points[:, 1] <= envelope.left + margin) & (points[:, 0] >= 0.0))
    return float(np.min(points[band, 0]) - envelope.front) if band.any() else math.inf


def swept_clear(points, v, w, envelope=Envelope(), margin=0.10,
                delay=0.4, braking=0.25, angular_braking=0.4):
    """Conservative constant-speed sweep through reaction + braking time.

    Extra travel throughout braking over-approximates a decelerating trajectory.
    Sampling inflation bounds inter-sample point motion. Provisional braking and
    delay parameters require physical measurements before commissioning.
    """
    if (len(points) == 0 or not np.isfinite(points).all()
            or not all(math.isfinite(x) for x in (v, w, margin, delay, braking, angular_braking))
            or margin < 0 or delay < 0 or braking <= 0 or angular_braking <= 0):
        return False
    horizon = delay + max(abs(v) / braking, abs(w) / angular_braking)
    steps = max(1, math.ceil(horizon / 0.05))
    if steps > 100:
        return False
    dt = horizon / steps
    padding = margin + (abs(v) + envelope.radius * abs(w)) * dt / 2
    for t in np.linspace(0.0, horizon, steps + 1):
        yaw = w * t
        if abs(w) < 1e-9:
            x, y = v * t, 0.0
        else:
            x, y = v / w * math.sin(yaw), v / w * (1 - math.cos(yaw))
        dx, dy = points[:, 0] - x, points[:, 1] - y
        local_x = math.cos(yaw) * dx + math.sin(yaw) * dy
        local_y = -math.sin(yaw) * dx + math.cos(yaw) * dy
        occupied = ((local_x >= envelope.rear - padding)
                    & (local_x <= envelope.front + padding)
                    & (local_y >= envelope.right - padding)
                    & (local_y <= envelope.left + padding))
        if occupied.any():
            return False
    return True
