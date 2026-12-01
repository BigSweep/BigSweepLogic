#!/usr/bin/env python3
"""Single command arbiter for wall, frontier, and recovery behaviors."""

from enum import Enum
import time

from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType


class State(Enum):
    WALL_FOLLOWING = "WALL_FOLLOWING"
    FRONTIER_NAVIGATION = "FRONTIER_NAVIGATION"
    RECOVERY = "RECOVERY"


class ExplorationCoordinator(Node):
    """Evaluate transitions and permit exactly one velocity source."""

    def __init__(self):
        super().__init__("exploration_coordinator")
        self.declare_parameter("command_timeout", 0.35)
        self.declare_parameter("recovery_settle_time", 2.0)
        # Nav2 remains usable before the optional wall behavior starts.
        self._state = State.FRONTIER_NAVIGATION
        self._resume_state = self._state
        self._handoff_active = False
        self._wall_state = "inactive"
        self._commands = {"wall": Twist(), "nav": Twist(), "recovery": Twist()}
        self._command_times = {key: None for key in self._commands}
        self._recovery_started = None
        self._sensor_fault = True
        self._sensor_seen = None
        self._sensor_ever_healthy = False
        self._sensor_stop_latched = False
        self._output = self.create_publisher(Twist, "/cmd_vel", 10)
        self._state_output = self.create_publisher(
            String, "/exploration_coordination_state", 10
        )
        self.create_subscription(
            Twist, "/cmd_vel_wall", lambda msg: self._command("wall", msg), 10
        )
        self.create_subscription(
            Twist, "/cmd_vel_navigation",
            lambda msg: self._command("nav", msg), 10,
        )
        self.create_subscription(
            Twist, "/cmd_vel_behaviors",
            lambda msg: self._command("recovery", msg), 10,
        )
        self.create_subscription(
            Bool, "/frontier_handoff_requested", self._handoff, 10
        )
        self.create_subscription(
            Bool, "/wall_tracing_active", self._wall_active, 10
        )
        self.create_subscription(
            Bool, "/frontier_navigation_complete", self._frontier_complete, 10
        )
        self.create_subscription(Bool, "/physical_contact", self._contact, 10)
        self.create_subscription(
            String, "/wall_behavior_state", self._wall_state_changed, 10
        )
        self.create_subscription(Bool, '/wall_sensor_fault', self._sensor_health, 10)
        self.create_service(Trigger, '~/reset_sensor_stop', self._reset_sensor_stop)
        self._watchdog_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.05, self._evaluate, clock=self._watchdog_clock)
        self.get_logger().info(
            "Coordinator owns /cmd_vel; Nav2 is enabled until wall control claims it."
        )

    def _command(self, source, message):
        if self._sensor_blocked():
            return
        self._commands[source] = message
        self._command_times[source] = time.monotonic()
        if source == "recovery" and self._moving(message):
            if self._state != State.RECOVERY:
                self._resume_state = self._state
                self._transition(State.RECOVERY, "Nav2 recovery command")
            self._recovery_started = self.get_clock().now()

    def _handoff(self, message):
        self._handoff_active = message.data
        if message.data and self._state == State.WALL_FOLLOWING:
            self._transition(
                State.FRONTIER_NAVIGATION,
                "wall behavior confirmed lack of mapping progress",
            )

    def _wall_active(self, message):
        if (
            message.data
            and not self._handoff_active
            and self._state == State.FRONTIER_NAVIGATION
        ):
            self._transition(State.WALL_FOLLOWING, "wall behavior claimed control")

    def _frontier_complete(self, message):
        if message.data and self._state == State.FRONTIER_NAVIGATION:
            self._handoff_active = False
            self._transition(State.WALL_FOLLOWING, "frontier goal completed")

    def _contact(self, message):
        if message.data and self._state != State.RECOVERY:
            self._resume_state = self._state
            self._recovery_started = self.get_clock().now()
            self._transition(State.RECOVERY, "physical-contact safety event")

    def _wall_state_changed(self, message):
        self._wall_state = message.data

    def _sensor_health(self, message):
        self._sensor_seen = time.monotonic()
        self._sensor_fault = bool(message.data)
        if message.data:
            self._sensor_stop_latched |= self._sensor_ever_healthy
            self._discard_commands()
            self._output.publish(Twist())
        else:
            self._sensor_ever_healthy = True

    def _discard_commands(self):
        self._commands = {key: Twist() for key in self._commands}
        self._command_times = {key: None for key in self._commands}

    def _sensor_blocked(self):
        if self._sensor_seen is None:
            return False  # Wall tracer is optional until it announces itself.
        age = time.monotonic() - self._sensor_seen
        if not 0.0 <= age <= 0.35:
            self._sensor_stop_latched = True
        return self._sensor_fault or self._sensor_stop_latched

    def _reset_sensor_stop(self, request, response):
        del request
        fresh = (self._sensor_seen is not None
                 and 0.0 <= time.monotonic() - self._sensor_seen <= 0.35)
        response.success = fresh and not self._sensor_fault
        response.message = ('sensor stop cleared; waiting for new commands' if response.success
                            else 'fresh healthy wall sensor heartbeat required')
        if response.success:
            self._sensor_stop_latched = False
            self._discard_commands()
            self._output.publish(Twist())
        return response

    def _transition(self, state, reason):
        if state == self._state:
            return
        previous = self._state
        self._output.publish(Twist())
        self._state = state
        self.get_logger().info(f"{previous.value} -> {state.value}: {reason}")

    @staticmethod
    def _moving(command):
        return abs(command.linear.x) > 1e-4 or abs(command.angular.z) > 1e-4

    def _fresh(self, source):
        stamp = self._command_times[source]
        return stamp is not None and 0.0 <= time.monotonic() - stamp <= float(
            self.get_parameter("command_timeout").value
        )

    def _evaluate(self):
        if self._sensor_blocked():
            self._discard_commands()
            self._output.publish(Twist())
            self._state_output.publish(String(data='SENSOR_STOP'))
            return
        now = self.get_clock().now()
        if self._state == State.RECOVERY:
            if self._fresh("recovery"):
                command = self._commands["recovery"]
            else:
                command = Twist()
            if self._recovery_started is not None and not self._moving(command):
                quiet = (now - self._recovery_started).nanoseconds / 1e9
                if quiet >= float(
                    self.get_parameter("recovery_settle_time").value
                ):
                    self._transition(self._resume_state, "recovery settled")
        elif self._state == State.FRONTIER_NAVIGATION:
            command = self._commands["nav"] if self._fresh("nav") else Twist()
        else:
            # Wall acquisition/alignment deliberately uses Nav2. Direct wall
            # states use the isolated wall channel.
            nav_alignment = self._wall_state in {
                "claiming_nav2_for_wall_alignment",
                "nav2_align_parallel_to_right_wall",
            }
            source = "nav" if nav_alignment else "wall"
            command = self._commands[source] if self._fresh(source) else Twist()
        self._output.publish(command)
        self._state_output.publish(String(data=self._state.value))


def main(args=None):
    rclpy.init(args=args)
    node = ExplorationCoordinator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._output.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
