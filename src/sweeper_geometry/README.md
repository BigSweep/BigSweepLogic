# Experimental geometry navigation

This opt-in package separates a 20 Hz hallway navigator from a 50 Hz velocity
safety process. Sensor acquisition remains in the existing drivers. Wall fitting,
centering, speed selection, corner decisions and reference-loss handling are
ordinary modules in the navigator. There are no Nav2, SLAM, costmap, OpenCV or
GUI dependencies in this runtime.

This is an initial experimental mode, not a replacement for an existing operating
launch. Its launch defaults to simulation time, starts no hardware, publishes
checked commands to `/geometry/checked_cmd_vel`, and starts the gate **disarmed**.
Do not remap the output to a physical motor input until command ownership,
controller watchdogs and the physical stopping envelope have been commissioned.
Existing teleop/GUI direct `/cmd_vel` producers are not protected by this isolated
gate. A software gate is not an electrical emergency stop.

## Interfaces

| Interface | Type | Contract |
|---|---|---|
| `/scan` | LaserScan | Full angular observations, valid acquisition stamps; TF to base_footprint at acquisition time |
| `/odom` | Odometry | `odom` → `base_footprint`, finite planar pose/twist, valid quaternion/stamp |
| `/geometry/cmd_vel_request` | TwistStamped | Axle-frame motion request; fresh, increasing stamps, supported axes only |
| `/geometry/checked_cmd_vel` | Twist | Sole experimental output, always zero when disarmed, stale or latched |
| `/velocity_safety/emergency_stop` | Bool | True latches stop; false does not clear it |
| `/velocity_safety/set_enabled` | SetBool | Arm only with healthy observations and indicated stationarity; false disarms |
| `/velocity_safety/reset` | Trigger | Clear latch while fresh/stationary, leave disarmed, discard cached commands |
| `/geometry_navigator/reset` | Trigger | Reset a controller fault while fresh/stationary |
| `~/status` on both nodes | String/JSON | Bounded 2 Hz state/reason/command diagnostics |

The gate independently validates sensor data and timestamps, performs a nonblocking
acquisition-time TF lookup, and checks the candidate swept footprint. Header age
and monotonic receipt age are checked separately. Steady-clock timers continue
through a paused ROS clock. Timeouts, invalid commands, emergency stop and swept
obstacles latch the gate. Restored data cannot replay the previous command: reset,
arm and a post-arm newly stamped request are required. Driver/device watchdogs
remain necessary for gate/host failure.

No joystick input is provided in this experimental profile. Adding selected
operator input requires preserving the same final output ownership and stamped
command/deadman contract; do not add a direct publisher to the driver topic.

## Geometry and provisional gates

`config/geometry.yaml` owns this mode's footprint `[front, rear, left, right]` in
metres from the axle: `[1.05, -0.26, 0.35, -0.45]`. A regression test compares this
with existing Nav2 footprints. Existing assets are retained; this file is not a
new physical measurement.

Robust line fitting uses bounded side ROIs, at least 8 points, 0.7 m span and
0.08 m RMS/inlier bounds. These are provisional geometric rejection policies;
synthetic tests establish algorithm behavior, not physical accuracy. Two
compatible walls produce centering; one reliable right wall permits right-wall
following. The selected side never changes just because a wall disappears.
Uncertain references produce stationary hold.

Missing/no-return rays are unknown. At least half the rays and two finite valid
samples in **each 45-degree sector** are required before swept-body checks.
This is deliberately conservative and can deny motion in open spaces or around
self-filtered scans. It does not establish continuous observed free space between
rays or detect glass, drop-offs or obstacles outside the LiDAR plane. Sector
coverage and clearance need physical sensor characterization before widening
these policies. Preserve optional depth protection for obstacles outside the
LiDAR plane in the commissioned system; this prototype does not fuse depth yet.

Sweeps inflate the rectangle by 0.10 m and a sampling-motion bound, use at most
100 time steps, and conservatively hold speed over a reaction/braking horizon.
Speed decisions use a 0.15 m front margin. Provisional values: reaction allowance
0.4 s, linear braking 0.25 m/s², angular braking 0.4 rad/s². They are engineering
assumptions, **not measured stop guarantees**. Maximum request 0.25 m/s,
0.35 rad/s; normal speed 0.20 m/s. Sensor age 0.3 s, command age 0.2 s,
future-stamp tolerance 0.02 s. Arming/reset stationarity gates are indicated
speed ≤0.02 m/s and yaw rate ≤0.03 rad/s, based on odometry only, not independent
proof that the robot is stationary. Physical criteria require validation.

Turns are disabled by default. Optional turns are stationary quarter-turns with
whole-maneuver sweep checks, odometry heading completion, and a 12 s timeout.
Timeout latches a controller fault until reset. This is not a validated solution
for every narrow corner or convex hallway turn. No automatic reverse recovery,
cleaning-loop completion, brush-swath coverage guarantee, sparse topological
planner or cleaning-relay control is implemented. Those require labelled
scenarios and physical geometry/coverage requirements. Defaults hold when
uncertainty exceeds this mode's supported behavior.

## Offline evaluation

Build into a separate install space and source it with the existing Humble
underlay. An isolated simulation/mock graph can run:

```bash
ros2 launch sweeper_geometry geometry_navigation.launch.py
```

Do not run this in a hardware-connected ROS domain. The committed integration
test creates only synthetic sensors, TF, navigator, gate and probe nodes, in a
child process on localhost domain 97. It never creates a driver or motor output.

Read a SQLite bag directly without ROS publication:

```bash
ros2 run sweeper_geometry geometry_bag_audit /path/to/bag_0.db3 \
  --assume-axle-aligned --output /new/path/result.json
```

The assumption is explicit: this initial offline harness does not resolve bag TF.
It checks scan/odom acquisition timing, computes scan-triggered decisions, and
reports state counts, compute percentiles, CPU time and peak harness RSS. It
cannot measure deployed update jitter, transport/actuator latency, alignment
accuracy, stopping distance or corner success without independent labels/truth.
Outputs are exclusively created to preserve previous results. Current stationary
and vibration bags are useful negative cases; they are not hallway task trials.
