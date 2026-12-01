# Right-wall commissioning prototype — incomplete integration

This is an isolated, disabled-by-default prototype, NOT a completed hardware navigation system.
No existing launch or motor input is modified. No left-wall selector exists.
Only preview topics are launchable. Do not remap the preview output to motors yet.

## Evidence and geometry

Workspace: `/home/user/BigSweepLogic_merge_autonomous`; no applicable AGENTS.md found
in the workspace or its parent directories. Existing working tree was clean.

The active [navigation bringup](../create_robot/create_driver/launch/complete_robot_navigation.launch.py)
loads [rectangular_robot.urdf.xacro](../create_robot/create_description/urdf/rectangular_robot.urdf.xacro),
not the small generic_robot.urdf. Geometry below follows joint transforms, not comments.
All active shapes are primitives; no mesh scale is involved. Legacy Create meshes
are unrelated to the selected rectangular model and have not been dimensioned.

| Item | Model value / finding |
|---|---|
| Body | 0.8 × 0.6 × 0.1 m; base_link box center (0.4,0,0.17) |
| Wheels | radius 0.112 m, width 0.05 m, separation 0.57 m |
| base_link | +0.112 x relative to base_footprint |
| Drive axle | +0.112 x relative to base_link, hence +0.224 relative to base_footprint |
| Body XY in base_footprint | x=[0.112,0.912], y=[-0.30,0.30] |
| Caster | center x=0.912, radius 0.112; rigid envelope reaches x=1.024 |
| Rear wheel XY | x=[0.112,0.336], outer y=±0.31 |
| Rigid conservative AABB | x=[0.112,1.024], y=[-0.31,0.31]; prototype extends rear to -0.05 |
| LiDAR | (0.224,0,0.35) in base_footprint, yaw pi; see lidar.urdf.xacro |
| Right brush | center (0.912,-0.275,0.15), radius 0.15; visual only, no collision |
| Cleaning reach | rightmost y=-0.425; target line distance 0.425 m from frame origin |
| Rigid side clearance | 0.115 m at target for a parallel wall |
| Brush contact | provisional tip contact, no overlap; stiffness/hub envelope unknown |
| Camera | no mounting transform found; FOV/stopping-region coverage unverified |

base_link is NOT axle-centered despite comments. Do not fix transforms without
checking physical measurements and odometry conventions. User-confirmed drive geometry is now 0.57 m separation and 0.112 m radius in both driver and model. The prototype retains its larger x=1.04 conservative collision boundary. Existing radius-dependent model offsets and caster sizing follow the new radius; axle-frame semantics still require resolution.
Right brush distance at its forward x also depends on heading; tracking currently
uses frame-origin perpendicular distance, so alignment under curvature is unvalidated.

[Motor driver](../create_robot/create_driver/src/generic_motor_driver.cpp): Twist input
cmd_vel, odom output, configurable base frame; latch_cmd_duration defaults 0.2 s.
Wheel command cap defaults 980 mm/s per wheel. Positive angular command uses the
existing motor wiring convention. Encoder timeout returns before the update's stop
send; host process failure and firmware watchdog require separate verification.
No firmware watchdog claim is made. No driver changes were made.

Existing twist_mux routes joystick priority 100, behaviors 50, mapping 20, navigation 10.
Behavior commands bypass the smoother. Existing Nav2 smoothing does not protect
wall commands; no collision monitor is launched in the inspected hardware bringup.
Existing locks must be preserved during eventual integration; this prototype does
not replace or bypass them.

Installed: ROS Humble rclcpp 16.0.19, Nav2 1.1.20, twist_mux 4.3.0,
rplidar_ros 2.1.4, realsense2_camera 4.58.4. API evidence includes installed
collision_monitor_params.yaml: Humble flat numeric polygon points and max_points,
and Twist velocity processing. Active LiDAR launch uses rplidar_ros, NOT sllidar_ros2;
no driver migration is attempted. Scan subscriber uses SensorDataQoS best effort.
Actual offered QoS, scan timing, camera streams and live TF have not been measured.
Device nodes video6/video7 are present; this does not identify a D455.
No recorded bag was identified in the inspected project.

## Architecture

```mermaid
flowchart LR
 W[Right wall controller] -->|wall_cmd Twist| M[Mission explicit owner]
 N[Nav2 controller and behaviors] -->|nav2_cmd Twist| M
 M -->|selected_cmd| S[Humble velocity smoother 30 Hz]
 S -->|smoothed_cmd| C[Collision monitor]
 D[Reduced depth obstacles] --> C
 L[LaserScan and TF] --> W
 L --> C
 C -->|/wall_preview/final_cmd| P[Preview only]
```

Eventually insert existing manual override/locks before the common smoother and
monitor, with collision monitor last before motor driver. All Nav2 executing
sources must converge on nav2_cmd upstream of selection; remove their duplicate
smoother in that dedicated launch. DO NOT run this beside existing bringup and
assume command exclusivity at the motors. Existing bringup remains unchanged.

Mission starts IDLE. start_wall requires fresh FOLLOW; relocation_goal accepts an
explicit PoseStamped in IDLE/WALL_FOLLOW, gates the old owner, then sends an async
NavigateToPose. Stop gates immediately and cancels; terminal result must arrive
within 2 seconds. Timeout/rejection enters FAULT. Goal completion returns IDLE,
never automatically resumes. Resumption requires fresh right boundary and explicit
start_wall. Planning-only requests can use another action client without ownership.
Selected source loss becomes FAULT with zero, never another owner. Inactive zero
commands are ignored. Twist has no source timestamp: receipt freshness cannot reject
arbitrarily delayed DDS samples. A stamped internal command/session protocol is
still needed for rigorous source-generation freshness across handoffs.

## Decision matrix and implemented subset

| Priority / condition | State | Current behavior |
|---|---|---|
| Disabled, stale scan, invalid scan or TF failure | STOP | immediate zero |
| Supervisor NAV2 | NAV2_ACTIVE concept | gates wall source; controller still estimates |
| Immediate footprint hit | STOP | scan invalidated, zero |
| Front clearance below stopping budget | BLOCKED | zero; no unverified corner turn |
| Three distinct reliable right observations | FOLLOW | distance/heading feedback |
| Previously followed wall lost briefly | GAP_OR_OUTER_CORNER | 0.10 m/s heading hold up to 0.5 s |
| Wall absent beyond recovery timeout | BLOCKED | zero |
| No reliable wall | ACQUIRE | zero pending swept-envelope implementation |
| Front approaching and left sweep verified | INNER_CORNER | NOT implemented; stops instead |

Steering omega=clamp(1.5*heading-1.2*(distance-target), ±0.5), positive left.
Forward tangent is enforced. Continuous speed falls with angular demand, confidence,
and front clearance; smoother supplies acceleration limits. Scan fitting occurs
once per accepted scan and is O(N), with 20,000-point bound. Segmentation uses 0.18 m
endpoint discontinuities. This is a starting estimator; robust residual gating,
wall identity persistence, corner/gap hysteresis, swept-envelope ray coverage,
odometry stuck detection, recovery bounds by distance/yaw, and doorway completion
remain required. Infinity is currently unknown, not free; >90% finite requirement
is deliberately restrictive and may reject ordinary A1 scenes. Sparse invalid beams
can still obscure the corridor: do not enable commissioning_validated on hardware.

Stopping model: v*total_latency + v²/(2*measured_braking_deceleration) + margin,
measured ahead of x=1.04 envelope. Missing latency/braking keeps output disabled.
Freshness 0.4 s is provisional, NOT derived from measured A1 jitter. Scan timing
is header-based; replay must use consistent ROS time. Clock reset currently needs
node restart because monotonically accepted scan stamps are required.

## Depth plan and missing gate

Collision monitor is configured to require depth_obstacles as well as scan; missing
input should stop it. Reducer is NOT implemented. Before activation verify installed
RealSense launch arguments and choose depth-only, no alignment/RGB/IR, reduced profile
and decimation at 10–15 Hz supported by the device. Transform points at capture time
into base_footprint, then apply height/self filtering; retain low obstacles above
floor uncertainty. Invalid depth remains unknown, including a cloud with no valid
coverage. A fresh empty cloud must not establish free space. Need explicit coverage
health gate in supervisor; camera timestamps alone are insufficient. Measure pose,
minimum usable range and FOV intersection with stopping corridor; document near,
side and occluded blind regions. No FOV or stopping-range dimensions are invented.

## Build and offline preview

```bash
cd /home/user/BigSweepLogic_merge_autonomous
source /opt/ros/humble/setup.bash
colcon build --base-paths src/right_wall_follow --build-base build_wall --install-base install_wall --packages-select right_wall_follow
colcon test --build-base build_wall --install-base install_wall --packages-select right_wall_follow --event-handlers console_direct+
colcon test-result --test-result-base build_wall --verbose
source install_wall/setup.bash
# Isolate from any physical graph; NEVER attach replay command outputs to motors.
export ROS_DOMAIN_ID=89
ros2 launch right_wall_follow preview.launch.py
# Full prototype pipeline (still preview output only):
ros2 launch right_wall_follow pipeline_preview.launch.py
```

Replay when a bag is available: in this isolated domain run controller directly with `ros2 run right_wall_follow controller --ros-args
-p use_sim_time:=true -r wall_cmd:=/wall_preview/cmd_vel`, then
`ros2 bag play BAG_PATH --clock --topics /scan /tf /tf_static /odom`.
Default disabled controller should publish only zero. Synthetic/core tests do not
validate closed-loop tracking or clearance. No simulation success is claimed.
Existing rectangular_classic_nav2_sim.launch.py can supply geometry/sensors in a
separate domain, but autonomous integration and scripted corner fixtures remain work.

## Hardware commissioning — not executed, not ready

1. Resolve model/driver wheel calibration, axle frame, rigid brush hub and D455 pose.
2. Implement missing swept-path, depth coverage, odometry and ownership-generation gates.
3. Integrate a dedicated hardware launch with manual override/locks and common monitor;
   audit publisher graph: only final monitor may publish motor input.
4. With explicit physical-test authorization, operator and independent stop, verify
   driver/firmware timeout, encoder-loss stop and every node-failure stop before motion.
5. Capture `/scan /tf /tf_static /odom` and depth plus command/state topics to a bag;
   measure `ros2 topic hz /scan` and stamp/receipt jitter under planning and depth load.
6. Measure braking and full acquisition→actuator latency with bounded tests; compute
   clearance and freshness together. No assumed deceleration constitutes validation.
7. Tune perception first, then straight wall at <=0.25 m/s, corners/gaps at 0.10 m/s,
   depth obstacles, and Nav2 cancellation/handoff. Verify right brush contact visually.
8. Higher speed requires measured stopping distance and tracking validation again.

For profiling, run `pidstat -r -u -p PID 1` during replay with planning/depth enabled,
and collect control/scan receipt timestamps. This environment has no representative
sensor workload: no robot CPU/memory/latency figures are claimed.

## References and licensing

Original implementation; no external code copied. Package metadata declares Apache-2.0.
Inspected installed Humble interfaces rather than assuming current upstream defaults.
Requested references: [ROS examples](https://github.com/ros2/examples/tree/humble),
[Nav2 Humble](https://github.com/ros-navigation/navigation2/tree/humble),
[twist_mux](https://github.com/ros-teleop/twist_mux),
[SLAMTEC](https://github.com/Slamtec/sllidar_ros2),
[RealSense](https://github.com/realsenseai/realsense-ros),
[NOAA geometry example](https://github.com/NOAA-dev/ros2-wall-follower).
GitHub branch fetches for ROS examples/Nav2 were restricted in the browser.
Upstream license audits and version-specific driver source review remain incomplete;
no algorithm repository is treated as production motor control.

## Latest chassis measurements (supersedes earlier body dimensions)

User measured front +0.72 m and rear -0.24 m relative to the drive axle,
left/right ±0.305 m. Chassis length is 0.96 m, width 0.61 m, center +0.24 m
ahead of axle. Active Xacro chassis visual/collision/inertial XY origins updated.
Existing frame offsets and unmeasured sensor, caster and brush mounts retained
pending vertical clarification. Reported chassis height 0.02 m is ambiguous
(thickness versus ground clearance); no vertical change applied. Earlier geometry
table body dimensions are historical. Legacy standalone rectangular URDF remains
a different layout and has not been converted to this measured chassis geometry.

### Confirmed ground clearance and corrected frames

Ground clearance is 0.02 m (not thickness). Active Xacro now places base_footprint
at ground directly beneath axle midpoint and base_link 0.112 m above it. Drive
wheel centers are at (0,±0.285,0) in base_link. Chassis XY bounds in either frame
are x=[-0.24,0.72], y=[-0.305,0.305]. Chassis center is x=0.24. Thickness remains
the previous provisional 0.1 m; bottom is z=0.02 in base_footprint. Sensor/caster/brush
mounts retain their prior axle-relative positions: LiDAR (0,0,0.35), IMU
(0.15,0,0.15), caster (0.688,0,0.112), brush (0.688,-0.275,0.15),
all in base_footprint. These mounts are still model assumptions, not measurements.
Nav2 rear bounds extended to -0.26 m; controller/monitor rear envelopes also extended.
Older geometry tables above are superseded by this section.

### Latest sensor measurements and newly located camera reference

User confirms LiDAR center x=0.10 m ahead of axle, y=0, scan plane z=0.955 m
above floor. Active Xacro updated: base_link mount (0.10,0,0.843). Existing yaw pi
is retained pending orientation verification. D455 housing is also centered y=0.
A separate workspace contains `/home/user/BigSweepLogic/src/create_robot/create_description/urdf/d455_mount.urdf.xacro`: camera glass-plane/housing-midheight reference
is 0.100 m forward and 0.025 m below LiDAR reference, robot axes; level forward
orientation assumed. Applying this would give housing reference (0.20,0,0.930)
in base_footprint. That relationship needs user confirmation because the older
LiDAR reference point might differ from the newly measured scan center. Camera
mount has not yet been added to this workspace. Vendor d455_link is offset from
housing center (not y=0); use installed vendor geometry rather than centering
the optical frame directly. This supersedes earlier claims that no camera
mounting model exists anywhere on this machine; it was absent from the selected workspace.

### Confirmed D455 mount (27 mm drop, supersedes 25 mm reference)

User confirmed camera glass-plane/housing-midheight reference is 0.10 m ahead
of LiDAR center and 0.027 m below its scan plane, y=0, facing forward/level.
Added create_description/urdf/d455_mount.urdf.xacro using installed vendor model.
Reference in base_footprint: (0.200,0,0.928) m; in base_link: (0.200,0,0.816) m.
Vendor d455_link depth origin differs: (0.19545,0.0475,0.928) in base_footprint.
Its sideways offset is internal geometry, not an off-center housing.
The vendor mesh uses 0.001 scale from millimeters to meters.
Robot state publisher owns mounting chain through d455_link; camera driver must
use camera_name=d455 and base_frame_id=link (resulting frame d455_link), publishing
calibrated internal TF. Confirm actual resolved frame names before integration.
Do not additionally publish a static base_link-to-camera transform. Default
nominal extrinsics false avoids duplicating calibrated internal frames. For offline
visualization only, xacro argument d455_nominal_extrinsics:=true creates nominal
internal frames; do not combine those with live calibrated TF publishers.
Camera driver launch has not been added. Depth coverage/minimum range and physical
scan/camera orientation still require commissioning; position measurements alone
are not evidence of obstacle visibility. Other workspace was not modified.

### Confirmed chassis thickness and retained sensor orientation

User confirmed chassis thickness 0.56 m. With underside at 0.02 m, top is
0.58 m and center is 0.30 m above floor (0.188 m above base_link).
Active Xacro visual, collision, and inertial origins follow these dimensions.
User requested existing LiDAR yaw pi and level, forward D455 orientation be
retained; orientation commissioning remains separate from this configuration.
Earlier provisional 0.1 m thickness statements are superseded. Existing inertia
tensor is an approximation, not recalculated from measured mass distribution.
