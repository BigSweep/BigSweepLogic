# Physical drive command authority and remaining commissioning work

## Scope and power-switch boundary

The operator reports a physical switch that removes the 12 V supply to the motors.
This is independent of ROS software. Its electrical isolation, coast/brake response,
stop distance and behavior on power restoration have not been measured here.
Software has no switch-position or motor-supply feedback. A controller can still
receive commands while motor power is off, so restoring 12 V while software is
armed can resume motion. Stop/disarm software before restoring motor power; then
require an explicit reset/arm sequence. Automatic prevention of this case needs
an independently verified power/switch feedback interlock. No physical motor driver
or relay hardware was started to implement or test these changes.

## One physical output owner

```text
joystick                 /cmd_vel_joy             priority 100
calibration              /cmd_vel_calibration     priority 80
Nav2 behavior server     /cmd_vel_behaviors       priority 50
wall follower            /cmd_vel_opencv_mapping  priority 20
Nav2 velocity smoother   /cmd_vel_navigation      priority 10
                              |
                    drive_command_authority
                    mode selection + stop latch
                              |
                /drive/cmd_vel (TwistStamped, base frame)
                              |
                    generic_motor_driver
                    driver fault latch + timeout
                              |
                        serial $spd
```

The basic, mapping, saved-map navigation and standalone driver launch files all
start this same authority. Each mode starts disarmed and latched. The legacy
`/cmd_vel` topic no longer reaches the physical driver. It remains available to
simulation; the older mux remains for the separate simulation launch. Experimental
geometry and wall-preview outputs remain isolated and are not newly connected to
hardware. This authority is command selection/stopping logic, not a collision
monitor or a certification of any upstream behavior.

Modes: manual accepts joystick only; navigation accepts joystick/behaviors/Nav2;
wall accepts joystick/wall; autonomy accepts joystick/behaviors/wall/Nav2;
calibration accepts only calibration. Mode changes require disarming and discard
cached input. Higher priority wins within a mode. Expiry of a selected nonzero
command latches a stop instead of falling back to another cached source. A normal
explicit zero may release an override. No input received while disarmed is cached
for later motion.

The driver accepts only finite planar stamped commands, newer than its reset and
previous accepted stamp, in its configured base frame. It checks header age and
monotonic receipt age separately. Graph checks require exactly one output
publisher named `drive_command_authority`; the authority also requires exactly one
driver-status publisher named `generic_motor_driver`. These checks detect accidental
conflicts, not malicious identity spoofing; no SROS2 security boundary is claimed.
A selected input also requires a single publisher; two joystick/calibration/etc.
producers on the same active input latch a stop rather than interleave commands.
Raw upstream Twist interfaces have receipt freshness, not acquisition timestamps;
source/session timing upgrades and loaded-system latency measurements remain work.

## Stop, reset and arm

- GUI and supervisor publish `/drive/stop_requests` JSON with a unique source
  session, increasing sequence and asserted state. True is held/repeated until
  acknowledgement; explicit release affects only that source and never clears
  the drive latch. GUI requests repeat at 10 Hz; supervisor requests at 2 Hz.
  A fresh asserted source blocks reset. Stop-source silence never automatically
  clears the drive latch. After >2 s without its heartbeat, an explicit stationary
  reset may acknowledge a disappeared source; a returning true request stops again.
- The authority alone publishes `/drive/emergency_stop` Bool. True independently
  latches driver and relay stops. False never resets them. An additional publisher
  on this output is an ownership fault and prevents reset.
- `/drive_authority/stop` Trigger latches the authority stop.
- `/drive_authority/reset` Trigger requests a driver reset and **does not arm**.
  The reply is only request acceptance. Wait for DISARMED status after matching
  driver session/generation acknowledgement. A newer stop invalidates a pending
  acknowledgement. Service and acknowledgement timeouts leave motion stopped.
- `/drive_authority/set_enabled` SetBool explicitly arms or disarms. Arming
  requires an acknowledged reset and fresh driver-indicated stationarity.
- `/drive_authority/status` reports state, mode, source, pending reset and reason.
  `/drive/status` reports driver session, fault generation, encoder freshness,
  indicated stationarity and stop state.

The manager exposes mode, Reset stop, Arm drive and Disarm drive controls.
Arming retains the preflight/operator requirements and requires a separate motion
confirmation. GUI stop bursts now assert the
latched stop, rather than competing with motion on the physical output topic.
Exploration supervisor stops also assert the final stop path. Clear/resume an
upstream exploration stop first, then reset and arm the final drive authority;
clearing the upstream condition alone never restores motor permission. Autonomy
mode also requires a fresh, enabled and unpaused exploration-supervisor heartbeat;
its loss or a supervisor session change revokes motion even if a wall/Nav2 producer
continues publishing. This is not a full Nav2 lifecycle/failure qualification.

The driver latches on absolute-encoder loss, invalid or stale stamped commands,
command silence or output ownership conflict. Its update loop sends zero rather
than returning early on encoder loss. Zeros bypass smoothing. Serial-write
failure latches a fault; host writes still do not prove controller acceptance.
Shutdown makes a best-effort zero serial write without depending on ROS being
alive. Serial exclusivity prevents a second normal opener while the driver owns
the port. Mock driver restart tests reconnect a PTY: holding its master open
retains the slave TIOCEXCL flag after SIGKILL. Real USB serial restart behavior
must be checked without actuation during commissioning.

## Timing assumptions

These values are engineering defaults, not measured physical stopping guarantees:

| Check | Default and provenance |
| --- | --- |
| Source receipt freshness | 0.2 s, aligned with the existing driver command latch |
| Driver command receipt/header age | 0.2 s; negative/future stamp allowance 0.02 s |
| Absolute encoder and driver-status freshness | 0.3 s; conservative initial health deadline, requiring hardware jitter measurement |
| Indicated stationarity for reset/arm | ≤0.02 m/s and ≤0.03 rad/s, reused from experimental geometry defaults; odometry is not independent rest evidence |
| Authority update | 50 Hz steady timer |
| Exploration supervisor freshness in autonomy mode | 1.0 s for its 2 Hz status loop; provisional, requires loaded-system validation |
| Stop-request source stale acknowledgement | >2 s without heartbeat; explicit stationary reset only |
| Driver update | Default 20 Hz; minimum configured 10 Hz, with quantization in stop response |
| Authority output caps | Joystick: ±1.5 m/s, ±2.5 rad/s, matching configured normal/turbo teleop range (updated December 8 by operator request). Other sources: ±0.25 m/s, ±0.35 rad/s provisional commissioning limits. Driver per-wheel cap still applies. |
| Relay lease | 500 ms with 100 ms host heartbeat; requires hardware validation |

A driver/executor/host hang can prevent serial stop delivery. The final authority
revokes its output on driver-status loss, but cannot force a suspended driver to
write. The supplied motor-controller protocol does not document a command-loss
watchdog; a historical query reports Motor_Version 1.7.3, not a verified watchdog
capability. Controller-side timeout behavior and independent power removal must
be qualified before physical trials.

## Relay protection — source prepared, no flashing

The host relay driver starts latched off, sends ALL_OFF at startup/shutdown and
on global stop, and rejects ON requests until explicit `/relay_controller/reset_stop`.
Reset requires firmware capability `RELAY_WATCHDOG_READY:500:RESET`, then sends
ALL_OFF, RESET_LEASE and HEARTBEAT. Legacy/unverified firmware cannot be enabled
through this host. The updated sketch requires a 500 ms heartbeat lease. Expiry
turns outputs off and latches: resumed heartbeats alone cannot restore permission
or output. RESET_LEASE leaves all relays off. Firmware input parsing preserves
newline command boundaries, including back-to-back reset/heartbeat commands.

The complete sketch compiles with the installed Arduino SAM core for an Arduino
Due Programming Port target. The firmware has not been flashed. Relay wiring, safe-state behavior, serial
acknowledgements and the installed board/firmware remain unqualified. Relays stay
optional and disabled by default. Helpers that access UART directly are operator
commissioning tools outside the ROS authority and must not be run concurrently.

## Recording and replay

Record final stamped commands, driver/authority state, stop requests and named
inputs alongside raw serial TX/RX and odometry. The manager remaps recorded
control traffic to `/replay/...` when playing bags so recordings cannot act as
normal live inputs. Use an isolated development environment for replay; this is
not a security policy for arbitrary third-party publishers.

## Verification and remaining work

Final verification on Ubuntu 22.04 / ROS 2 Humble:

- All seven core packages build successfully.
- Manager functional suite: **80 passed**, with the three existing lint modules
  explicitly excluded. Legacy full-repository lint is not claimed to pass.
- Registered behavior results contain **233 underlying cases, zero
  errors/failures/skips** across driver (177), simulation (14), wall-follow (5)
  and geometry (37). The final `colcon test-result` aggregate is 237 because it
  also includes four current CTest wrappers; wrapper counts vary with focused
  reruns. The drive PTY suite contributes 19 end-to-end cases, including source
  ownership conflicts, stop/reset races, driver/authority death, encoder loss,
  paused ROS clock, bad commands and supervisor loss with an active producer.
- Relay host PTY test and compiled watchdog policy test pass. The complete relay
  sketch compiles for `arduino:sam:arduino_due_x_dbg` using installed SAM core
  1.6.12: 35,736 bytes of flash. Compilation is not installed-firmware evidence.
- Isolated offscreen GUI check passes with no managed hardware processes started;
  physical authority controls are disabled without a live authority. All 44
  installed configuration/launch/URDF files checked match source after rebuilding
  an older copied launch file.
- `git diff --check` and scoped Python undefined-name/syntax checks pass.

All drive integration tests use pseudo-terminals and private localhost ROS domains. They cover software
behavior, not hardware braking, switch effectiveness, a controller watchdog,
collision avoidance or field readiness. New limits must be reviewed against
measured timing/stopping behavior rather than relaxed to make a trial pass.


The mock observer was corrected to use a matching isolated DDS transport and
explicit executor context. PTY restart uses a newly connected mock device because
an open PTY master retains the slave exclusive-open flag after a killed client.
A broader run exposed that this installed Humble rclpy dispatches only the message,
not publisher MessageInfo, to Python subscription callbacks. The final protocol
therefore identifies stop-source sessions and sequences explicitly. Earlier failed
runs are diagnostic evidence, not passes; the final registered run above completed
with zero failures. No gates were weakened or tests removed to achieve that result.

Before physical driving: review this change, confirm the controller model/firmware
and command-loss behavior, verify the 12 V switch removes motor energy as intended,
and establish an operator-run commissioning envelope and measured abort/stop criteria.
Measure both normal zero-command stopping and power-cut/coasting behavior. Resolve
power-restoration interlocking/feedback or an accepted explicit stop/disarm procedure.
Relay firmware deployment and wiring checks are separate work; no flashing occurred.

### December 8 manual command range

Joystick commands, including manual overrides in navigation/wall/autonomy modes,
now retain the configured teleop range: 1.0 m/s normal, 1.5 m/s turbo, and
2.5 rad/s normal yaw (turbo yaw remains the existing 1.0 rad/s teleop default).
This removes the additional .25/.35 authority clamp for joystick only. Calibration
and autonomous producers keep those provisional caps. The driver still limits
individual wheel speed to its configured max_motor_speed (default 980 mm/s), so
full joystick requests may saturate there. Stop/reset/arm, freshness and ownership
checks still apply. This change does not compensate for the observed physical
under-speed or qualify stopping distances at the restored manual command range.

### Offline onboard communication

Physical control, supervision, sensing and recording use loopback-only DDS via
`tools/ros-local-env.sh`; Wi-Fi/internet availability is not a control prerequisite.
Local source freshness, driver feedback and supervisor heartbeat requirements still
apply. See [Offline operation](OFFLINE_OPERATION.md) for deployment and restart details.
