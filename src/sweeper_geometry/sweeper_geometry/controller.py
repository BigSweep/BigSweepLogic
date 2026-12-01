"""Hallway state machine; geometry and behavior are modules in one ROS node."""
from dataclasses import dataclass
import math

from .geometry import Envelope, fit_wall, front_clearance, swept_clear, wall_gap


@dataclass(frozen=True)
class Decision:
    v: float
    w: float
    state: str
    detail: str


class HallwayController:
    def __init__(self, envelope=Envelope(), speed=0.20, wall_clearance=1.0,
                 enable_turns=False):
        if not (math.isfinite(speed) and 0 < speed <= 0.25
                and math.isfinite(wall_clearance) and wall_clearance > 0):
            raise ValueError('invalid speed or wall clearance')
        self.envelope = envelope
        self.speed = speed
        self.wall_clearance = wall_clearance
        self.enable_turns = enable_turns
        self.reset()

    def reset(self):
        self.turn_start = None
        self.turn_started_at = None
        self.turn_direction = 1
        self.state = 'ACQUIRE'

    def decide(self, points, yaw, now):
        if self.state == 'FAULT':
            return Decision(0, 0, 'FAULT', 'explicit controller reset required')
        if not all(math.isfinite(v) for v in (yaw, now)):
            self.reset()
            return Decision(0, 0, 'FAULT', 'invalid odometry/time')
        left, right = fit_wall(points, 1), fit_wall(points, -1)
        clearance = front_clearance(points, self.envelope)
        if self.turn_start is not None:
            angle = math.atan2(math.sin(yaw - self.turn_start), math.cos(yaw - self.turn_start))
            if not 0 <= now - self.turn_started_at <= 12.0:
                self.reset()
                self.state = 'FAULT'
                return Decision(0, 0, 'FAULT', 'corner timed out')
            if angle * self.turn_direction >= math.pi / 2 - 0.08:
                self.reset()
                return Decision(0, 0, 'REACQUIRE', 'turn finished; acquire new walls')
            v, w, state = 0.0, 0.25 * self.turn_direction, 'TURN'
        elif clearance < self.wall_clearance:
            if not self.enable_turns:
                return Decision(0, 0, 'CORNER_HOLD', 'turns disabled pending corner qualification')
            # Prefer the selected right-hand side if its entire sweep is free.
            # Otherwise an inside corner uses the free left turn.
            direction = next((d for d in (-1, 1)
                              if self._full_turn_clear(points, d)), None)
            if direction is None:
                return Decision(0, 0, 'OBSTACLE_HOLD', 'no observed swept turn is free')
            self.turn_start, self.turn_started_at = yaw, now
            self.turn_direction = direction
            v, w, state = 0.0, 0.25 * direction, 'TURN'
        elif right is None and left is None:
            return Decision(0, 0, 'REFERENCE_LOST', 'no reliable wall; stationary reacquisition')
        else:
            if left is not None and right is not None:
                if abs(left.heading - right.heading) > 0.15:
                    return Decision(0, 0, 'REFERENCE_LOST', 'boundaries disagree')
                left_gap = wall_gap(left, 1, self.envelope)
                right_gap = wall_gap(right, -1, self.envelope)
                error = (left_gap - right_gap) / 2
                heading = (left.heading + right.heading) / 2
                state = 'CENTER'
            elif right is not None:
                error = self.wall_clearance - wall_gap(right, -1, self.envelope)
                heading, state = right.heading, 'FOLLOW_RIGHT'
            else:
                # Preserve a consistent right-hand strategy rather than changing
                # sides just because the right wall is occluded.
                return Decision(0, 0, 'REFERENCE_LOST', 'right wall lost; no side switch')
            w = max(-0.35, min(0.35, 0.85 * error + 1.25 * heading))
            v = min(self.speed, self.speed / (1.0 + 3.0 * abs(w)))
            if math.isfinite(clearance):
                # Solve v*T + v^2/(2a) <= clearance-margin.
                available = max(0.0, clearance - 0.15)
                v = min(v, -0.25 * 0.4 + math.sqrt((0.25 * 0.4) ** 2 + 2 * 0.25 * available))
        if not swept_clear(points, v, w, self.envelope):
            return Decision(0, 0, 'OBSTACLE_HOLD', 'predicted swept envelope occupied')
        self.state = state
        return Decision(v, w, state, 'geometry accepted')

    def _full_turn_clear(self, points, direction):
        # Check the whole maneuver before initiating, rather than only the next
        # velocity command. Inflation in swept_clear also covers sampling gaps.
        import numpy as np
        for yaw in np.linspace(0, direction * math.pi / 2, 33):
            c, s = math.cos(yaw), math.sin(yaw)
            local = np.column_stack((c * points[:, 0] + s * points[:, 1],
                                     -s * points[:, 0] + c * points[:, 1]))
            if not swept_clear(local, 0.0, 0.25 * direction, self.envelope):
                return False
        return True
