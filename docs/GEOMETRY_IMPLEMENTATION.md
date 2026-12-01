# Incremental geometry implementation: verification and remaining work

2026-11-03. Implements the approved incremental approach; preserves the original
workspace, hardware protocol, measured sign/gear conventions, maps and operating
launches. No physical actuation or firmware changes were performed.

## Delivered

1. Corrected `complete_robot_mapping.launch.py`: raw driver odometry goes to
   `/wheel/odometry` with EKF enabled, and to `/odom` otherwise. TF ownership
   follows that selection. Regression tests resolve actual remappings and
   parameter values in mapping, rectangular and saved-map launches.
2. Existing physical follower: immediate zero/turn-only decisions bypass comfort
   smoothing; watchdog and invalid scans clear filter/wall history. Freshness
   uses advancing acquisition stamps plus monotonic receipt age and a steady
   watchdog. Missing observed forward space does not become a search command.
3. Existing custom mux: monotonic input timeout, steady timer, negative ages
   rejected. This improves freshness; it is not an independent safety gate.
4. Simulation tracer/coordinator: scan freshness/coverage validation, whole-source
   sensor-stop inhibition, cancellation of wall alignment, no acceptance of late
   pre-fault alignment success, and explicit reset without cached command replay.
5. Added missing driver CMake registrations for geometry, sensor integration and
   D455 launch tests; added simulation safety regression registration.
6. New opt-in `sweeper_geometry`: pure geometry/controller/safety modules, two ROS
   process boundaries, nonblocking TF checks, stamped command contract, explicit
   arm/reset/stop latching, bounded swept-envelope supervision, isolated default
   output, synthetic/mock graph and shutdown tests, read-only SQLite bag harness.
   No map or Nav2 requirement for this mode.

The experimental launch starts only navigator and safety nodes, with simulation
time defaulting true. It neither starts hardware nor changes existing driver
connections. See `src/sweeper_geometry/README.md` for exact interfaces, parameter
units and provisional policy/physical-model assumptions.

## Verification

Build and installation used separate directories under
`/home/user/sweeper_audit_2026-11-03/stage1`, preserving the usual workspace build
and install trees. The existing install supplies unchanged underlay dependencies.
Both modified CMake packages and the new Python package build. Gazebo reports an
existing CMake package-name warning; no build failure.

Registered behavior tests pass: 135 driver Python checks, 14 simulation checks,
and 37 experimental geometry checks (186 unique Python test cases). Colcon/CTest
also counts test wrappers; its reported total is larger. The selected driver
CTest run covers `test_*` behavior tests, not the pre-existing workspace-wide
copyright/C++ formatting/static-lint targets. The new package passes scoped
flake8 (110-character lines; conventional binary-operator continuation style).
`git diff --check` passes.

The first broad covariance run encountered DDS discovery failure: its parent
probe inherited a different network configuration from its localhost-only fake
serial driver. Repeating with consistent localhost/CycloneDDS configuration
passes all 11 covariance checks, and the registered run passes. Original failure
logs are retained; this was a fixture/environment failure, not a product failure.
Encoder initialization checks use a PTY, never the real controller.

The synthetic ROS graph confirms disarmed zero output, valid-data motion request,
stale-sensor stop, no automatic restoration of motion, explicit reset/rearm and
new request, and emergency-stop latching. Reset is rejected while emergency stop
remains asserted. Real process tests cover repeated SIGINT and SIGTERM. Installed
launch smoke starts two processes and shuts down cleanly. These are mock/isolated
ROS checks, not simulation physics or physical stopping qualification.

A positive synthetic 1,080-beam control benchmark measured p95 around 1.16 ms for
centering and 0.73 ms for the independent gate. Whole-quarter-turn initiation was
about 20.72 ms p95, 22.12 ms p99, with a 35 ms maximum outlier. This supports
keeping the geometry worker separate from the safety process; it does not prove
loaded-machine scheduling deadlines. Whole benchmark-harness peak RSS was about
31 MiB, not deployed node memory. Turns remain disabled by default.

Direct scan-triggered analysis of the October 28 bag: 564 scans, 51 sensor holds,
513 corner holds, p95 processing about 1.14 ms; whole harness peak RSS about
53 MiB. Axle-aligned sensor geometry is an explicit replay assumption. No TF bag
resolution, mission success, ground-truth alignment, timer jitter, transport
latency or physical stopping distance is inferred from these results.

Evidence and review patch are retained in
`/home/user/sweeper_audit_2026-11-03/stage1/`. `IMPLEMENTATION_REPORT.md` there
indexes logs and describes the baseline. Before snapshots and a patch relative
to those snapshots distinguish this work from the user's existing uncommitted
changes. No commits or resets were made.

## Gates still open

- Depth/height-aware collision protection is not fused into the experimental
  gate. LiDAR-plane geometry cannot detect every low/high obstacle or drop-off.
- The experimental corner policy handles conservatively checked stationary
  quarter-turns in synthetic scenarios. Convex/narrow corners and dynamic
  obstacles need labelled recordings and physics tests. Default behavior holds.
- No cleaning-swath coverage controller or automatic loop-completion claim is
  enabled. Measured brush swath, overlap requirements, repeated-corridor
  disambiguation and drift/error bounds are still needed.
- Physical braking, angular braking, command-to-actuator delay, controller
  stop-on-silence, relay safe states and the complete brush/body footprint need
  measured qualification. Existing historical calibration is preserved.
- The experimental gate protects only its isolated command path. Existing GUI,
  teleop and Nav2 producers still require an explicit final-owner migration
  before connecting this profile to a physical driver. No existing operating
  launch was replaced.
- Full CPU/RSS under recording/GUI load, command latency, independent alignment
  accuracy, physical stopping, corner/recovery rates and a complete cleaning
  duty cycle remain unmeasured.

Next work is dataset/physics qualification and measured safety-envelope work,
followed by a reviewable command-ownership integration. Production replacement
and physical commissioning remain separate approval gates from the architecture
and local software work already authorized.
