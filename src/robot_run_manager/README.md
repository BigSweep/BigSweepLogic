# Robot Run Manager

ROS 2 Humble desktop GUI for operating the real robot, collecting reproducible
runs, mapping, simulating, validating datasets, and moving code or data between
the robot and development computers.

## Safety

The GUI emergency stop publishes zero `/cmd_vel` messages and stops processes
started by this GUI. It cannot electrically isolate motors and does not replace a
physical, hardwired emergency stop. Keep the physical stop within reach whenever
hardware is powered.

Rosbag replay is restricted to **Development / simulation** mode because a bag
may contain recorded velocity commands. Use a separate ROS domain from any real
robot when replaying.

## Features

- role-aware preflight checks;
- guarded robot, mapping, Gazebo, Nav2, SLAM, RViz, and replay processes;
- confirmation-gated **Kill ROS Processes** hard-stop for stale ROS/Gazebo
  stacks, preceded by a zero-velocity burst;
- separately managed Gazebo server/window with an **Open Gazebo** recovery button;
- supervised frontier-based wandering to expand an active SLAM map;
- merged `create2_demo` corridor-museum world, rectangular sweeper, scan
  clearing, wall tracing, and supervised right-wall/frontier autonomous exploration;
- coordinated OpenCV frontier planning and clockwise wall following using the
  tuned 1.05 m offset, 0.28 m/s speed, and `/wall_tracing_active` handoff;
- Nav2-controlled wall acquisition that uses a robust straight-line fit for
  the nearest right-side LiDAR surface, aligns at the configured offset, and
  follows collinear 0.5 m waypoints for 3 m before direct tracing takes over;
- strict wall-control handoff after every global-planning interval: the fitted
  wall must exceed 5 m and the robot must be parallel and at the target offset;
- configurable **Behavior handoff timeout** sets how long the global planner
  retains control before wall acquisition may attempt another takeover;
- dead-end detection measures corridor entry depth and reserves wall-follower
  exit control for `depth × Dead-end exit priority`, suppressing planner/stale
  handoffs until that outbound distance is completed;
- automatic mission completion after sustained frontier exhaustion: wall
  following stops, Nav2 returns to the recorded start pose, and mapping ends;
- novelty-biased global planning that rewards reachable unknown-space gain and
  penalizes candidate route metres overlapping the robot's travel history;
- unavoidable revisit distance is exempted: with only one feasible route its
  revisit penalty is zero, and shared overlap among alternatives is not taxed;
- unavoidable mapped-area transit switches A* to a configurable safe wall
  offset, suspends revisit penalties, and permits a longer 25 m route horizon
  while traveling out to the next frontier;
- persistent **Configuration** tab with described sliders for every planner
  variable used by this application: wall geometry, route construction,
  frontier scoring, corridor inference, novelty, replanning, and recovery;
  values apply to the next behavior start;
- all configuration sliders are explicitly synchronized to the desktop
  settings store when the manager closes and restored on its next launch;
- every configuration section has its own defaults button so one subsystem can
  be reset without disturbing tuning values in the other sections;
- a persistent **Show Gazebo GUI** switch runs the simulation headless when
  unchecked, reducing graphics load while keeping Gazebo physics active;
- a persistent Gazebo GUI FPS selector limits client rendering to
  10/15/20/30/60 FPS without changing simulation or sensor timing;
- **Rebuild & Restart Manager** safely saves settings, rebuilds the complete
  workspace in a terminal, and relaunches the GUI with the updated code;
- a live, editable **Behavior Tree** tab uses `py_trees_ros` to show safety,
  localization, mission selection, wall tracing, corner geometry, recovery,
  and planner handoffs; selecting a leaf opens its persistent tuning controls;
- guarded rolling Nav2 route extension, adjustable with **Path extension
  interval**, adds farther frontier poses near the route tail without rapid
  mid-route preemption;
- configurable **Segment completion timeout** controls how long Nav2 may take
  to advance each 0.25 m progress segment before stalled-route recovery;
- configurable **Map discovery timeout** cancels a physically moving but
  unproductive route when it fails to add 1.0 m² of free map in time;
- **SLAM mapping** sliders tune map refresh/resolution, scan travel and heading
  thresholds, scan-buffer size/range, local link matching, and loop search;
- **Flag & Open Logs** writes a timestamped identifier to
  `log/user_log_flags.csv`, mirrors it into an active run's events, and opens
  the flag index plus recent log files in a terminal reader;
- one-click wall-mapping bringup starts the corridor world, RViz, SLAM, Nav2,
  chassis-aware LiDAR filtering, the global planner, and wall following;
- timestamped rosbag runs with JSON metadata and CSV event markers;
- map saving with safe file names;
- run summaries, stable 80/10/10 splits, and SHA-256 checksums;
- resumable SSH/`rsync` run upload and download;
- guarded Git pull and utility-scoped commit/push;
- live process output and ROS log-folder access.

## Build and run

```bash
cd ~/BigSweepLogic
source /opt/ros/humble/setup.bash
colcon build --packages-select robot_run_manager
source install/setup.bash
ros2 run robot_run_manager run_manager_gui
```

Install a clickable desktop icon:

```bash
ros2 run robot_run_manager install_desktop_launcher
```

Then double-click **Robot Run Manager** on the desktop. On Ubuntu, the first
launch may require right-clicking the icon and selecting **Allow Launching**.
The same installer is available inside the GUI as **Install Desktop Launcher**.
Each desktop launch builds the active `src` tree with
`colcon build --symlink-install --base-paths src`, sources ROS 2 and
`install/setup.bash`, then opens the GUI. Limiting discovery to `src` avoids
duplicate packages stored under nested transfer workspaces. The launcher builds
the seven retained packages, including the isolated geometry experiment.
Recordings default to `<workspace>/runs`; set `ROBOT_RUNS_DIR` to override it.

Set `ROBOT_WORKSPACE` before launching if the clone is not at `~/BigSweepLogic`:

```bash
export ROBOT_WORKSPACE=/absolute/path/to/BigSweepLogic
```

Repeat the clone/build commands on the other ROS 2 Humble machine. Select **Real
robot** on the robot computer and **Development / simulation** on the workstation.

## Run contents

```text
~/BigSweepLogic/runs/YYYY-MM-DD-HHMMSS/
├── bag/
├── calibration/           # snapshot of navigation/robot configuration
├── checksums.sha256       # created by validation
├── events.csv
├── metadata.json
└── summary.json           # created by validation
```

The requested recording topics include `/cmd_vel`,
`/cmd_vel_navigation`, Gazebo ground truth (`/gazebo/model_states` and
`/gazebo/link_states`), `/odom`, `/amcl_pose`, `/scan`, `/tf`, `/tf_static`,
`/joint_states`, simulation contact topics, and Nav2 diagnostics. Add camera or
other sensor topics to `RECORD_TOPICS` in `robot_run_manager/main.py` when those
sensors are installed.

Analyze simulation physics for a completed run with:

```bash
ros2 run robot_run_manager analyze_physics_bag ~/BigSweepLogic/runs/<run-id> --write-summary
```

The report compares Gazebo truth, odom, AMCL/map pose, integrated velocity
commands, wheel joint motion, lateral slip, and contact counts.

For the angular calibration test, start the current simulation, start recording,
then use **Angular Calibration Test** and **Analyze Angular Test** in the
**Collect real runs** section, or run:

```bash
ros2 run robot_run_manager angular_calibration --angular-speed 0.05 --duration 10.0
ros2 run robot_run_manager analyze_physics_bag ~/BigSweepLogic/runs/<run-id> --expected-yaw 4.0 --write-summary
```

The command is time-based, so the expected yaw is exactly
`angular_speed * duration`; the analyzer reports command, odom, and Gazebo yaw
against that expected value.

For the linear calibration test, start the current simulation, start recording,
then use **Linear Calibration Test** and **Analyze Linear Test** in the
**Collect real runs** section, or run:

```bash
ros2 run robot_run_manager linear_calibration --linear-speed 0.2 --duration 10.0
ros2 run robot_run_manager analyze_physics_bag ~/BigSweepLogic/runs/<run-id> --expected-distance 2.0 --write-summary
```

The command is time-based, so the expected distance is exactly
`linear_speed * duration`; the analyzer reports commanded, odom, and Gazebo
distance against that expected value.

Validation assigns each complete run to `train`, `validation`, or `test` using a
stable hash of its run ID. Entire runs remain together; frames from one run are
never split across datasets.

## Machine-to-machine transfer

Install `rsync` and configure SSH keys in both directions first. The GUI uses
non-interactive SSH and will not accept a password prompt:

```bash
ssh-copy-id user@other-computer
ssh user@other-computer true
```

Enter `user@other-computer`, its runs directory, and the direction in the GUI.
Transfers use checksums, resume partial files, and never use `--delete`.

## Git controls

Run datasets are excluded by `.gitignore`; GitHub carries code, not rosbags.

- **Download Code** runs `git pull --ff-only` only when the working tree is clean.
- **Upload Code** stages only `.gitignore` and `src/robot_run_manager`, requires a
  commit message and confirmation, commits, then pushes `HEAD` to `origin`.
- Any unrelated staged file blocks GUI upload.

Existing unrelated working-tree changes are intentionally not staged or altered.

## LiDAR standby in the GUI

When Real Robot is selected and `/dev/lidar` is present, the GUI starts a
driver and requests immediate motor sleep if no operation needs scans. For
mapping, autonomous exploration, and demo navigation, the GUI owns a separate `rplidar_ros/rplidar_node` process on `/dev/lidar` (115200 baud,
`laser_frame`). These stacks receive `use_lidar:=false` to avoid a second serial
owner. Standalone launches retain their default lidar startup behavior.

The status bar shows lidar state, a persistent idle timeout (default 60 seconds),
and an **LiDAR always awake** override for an already-started driver. The GUI
uses `/start_motor` and `/stop_motor` (`std_srvs/srv/Empty`), with driver
`auto_standby` disabled. Startup waits up to 15 seconds for the service and three
new scans after its response before launching the requested stack. Active mapping
and navigation stacks retain lidar demand even while stationary or paused;
recording and visualization alone do not retain demand. After the last stack
exits, the idle timer stops the motor while keeping the driver available.

Missing services, wake timeout, or lost scans block startup or stop active
lidar-dependent stacks. Emergency Stop cancels pending launches and requests
motor stop without delaying motion stopping. Normal GUI close allows the motor
stop request to finish before terminating the driver. The empty service response
only acknowledges the request; physical rotation must be verified on hardware.
External lidar drivers must be stopped before using GUI-managed lidar operations.
Simulation does not use these services.

On the robot, verify idle motor stop, wake before motion, cancellation during
wake, and GUI shutdown. Confirm the installed driver exposes both services and
that they physically control the motor; these checks cannot be replaced by the
software tests.

`UNMANAGED` means no GUI-owned driver is available and motor state is unknown;
it does not mean that the motor is stopped. Driver startup is attempted once
per GUI session automatically; an operation start can retry after a failure.

**Kill ROS Processes** first sends zero velocity and calls `/stop_motor`, then
runs force cleanup after acknowledgement or a five-second timeout. It retains
the lidar driver and its launcher to keep serial motor-stop control asserted;
terminating that driver has been observed to restart the connected motor. A timeout
is logged as unconfirmed motor stop. Automatic lidar startup and the always-awake
override are disabled during cleanup so they cannot restart the motor.

Motor tracking data is also recorded on `/motor_speeds` (integer M1/M2
commands), `/serial_tx` (commands successfully written to the motor controller),
and `/serial_rx` (received controller data, including total and real-time encoder
counts). Compare these with `/cmd_vel`, `/joint_states`, and `/odom` to analyze
wheel tracking. `/motor_speeds` reports command values even if a serial write
fails; `/serial_tx` records successful writes. These topics contain data when
the physical motor driver is publishing; simulation may not publish them.

## Measured robot geometry

The navigation reference `base_footprint` is at the ground projection of the
rear axle midpoint. `base_link` is 0.112 m behind it; both wheel centers and
the lidar are aligned with the axle in x. Drive wheel radius is 0.112 m and
wheel contact spacing is 0.57 m in the driver and simulation. The chassis rear
is 0.24 m behind the axle; the existing modeled front geometry is retained.
Local/global collision footprints and wall-clearance envelopes use x bounds
[-0.24, 1.05] m and y bounds [-0.45, 0.35] m relative to the axle. Forward and
side bounds remain conservative existing settings, pending measurement.
Restart all robot/simulation stacks after updating geometry, and check the
laser overlay against known walls before relying on an existing map.
The physics analysis default wheel radius is 0.112 m; use `--wheel-radius 0.12`
when analyzing older simulation runs recorded with the previous wheel geometry.

Additional navigation tuning topics include wheel-only odometry, raw/processed
IMU, diagnostics, parameter changes, global/local paths, MPPI trajectories,
wall alignment/trace paths, wall-control ownership, and individual command
sources before arbitration. `/battery_state` is requested when available;
listing a topic does not create a publisher or guarantee messages in the bag.
The motor driver currently has no dedicated battery/current or firmware PID
parameter publisher. Raw controller telemetry remains in `/serial_rx`.

Each new recording also starts a background snapshot in `calibration/runtime/`:
`topics.txt` lists discovered topics/types, node YAML files contain live ROS
parameters, and `manifest.json` maps files to node names and reports failures.
Capture is bounded to 60 seconds with a five-second timeout per command and
reflects parameters near recording start, rather than an atomic snapshot.
Leave the GUI open until capture completes. Record firmware PID gains manually
when they are not exposed as ROS parameters. EKF, mux, lidar transform, and
simulation URDF source files are also included in the calibration folder.

## Scan pipeline cleanup and preflight

**Kill ROS Processes** removes leftover `scan_clearer.py`, truth relay, contact
monitor, wall tracer, and mapper helper processes, while retaining the stopped
physical lidar driver. Normal managed commands now run in separate process
groups: Stop signals the launch and its children together, with group cleanup
after three seconds even if the launch parent exited first.

**Preflight Check** fails on multiple local scan filters, filters left outside
a managed stack, or more than one publisher on `/scan_raw`, `/scan`, or
`/scan_clear`. A stopped pipeline with zero publishers is allowed. Before a
stack launch the manager repeats the process/publisher checks. For a running
filter, Preflight also reads its live parameters asynchronously with a five-second
timeout: topics must match the pipeline, scan-age limit must be at most 0.5 s,
and simulation requires zero clearing margin and a 0.05 s stamp offset.
Use Kill ROS, rerun Preflight, and start one stack when a check fails.
Checks detect duplicates and configuration problems; they do not measure
internal localization queue latency.


D455 recordings now request RGB (`color/image_raw`), decimated depth
(`depth/image_rect_raw`), point clouds (`depth/color/points`), combined IMU,
raw gyro/accelerometer samples and IMU calibration info under `/camera/d455/`.
They also request aligned depth and its camera info if alignment is enabled.
Color/depth camera info, TF, diagnostics, and local costmap output/updates are
included to compare what the camera saw with Nav2 obstacle decisions.
Topics without an active publisher simply receive no messages; recording does
not enable extra camera streams or depth alignment. This also records IMU data
when EKF gyro fusion is disabled. Restart the manager and start a new recording
to load the updated list. Images and point clouds increase bag size and disk I/O.


The physical motor driver now waits for a valid absolute encoder baseline before
publishing odometry and uses it for both pose and velocity. This prevents a large
startup twist spike from accumulated controller counts. After updating, restart
the driver and EKF together; the code change cannot repair an EKF state already
corrupted by the old startup behavior. Covariance tuning is unchanged.


Wheel odometry now has separate configurable pose/twist covariance diagonals.
Physical bringups load `generic_motor_driver/config/wheel_odometry_covariance.yaml`
and accept `wheel_covariance_file:=/absolute/path/to/custom.yaml`. The driver
supports validated live ROS parameter updates; invalid updates leave the previous
matrices intact. See create_driver/config/WHEEL_ODOMETRY_COVARIANCE.md for order,
units and persistence. Recording snapshots capture the shared file and live
parameters. Provisional diagonal values remain 1e-5, with cross-terms now zero.

Recording now supports lightweight capture and independent logging evidence. See [Recording diagnostics and stable operation](RECORDING_LOGGING.md) for files, limits, and the recommended stability checks.

Use the [RGB-D camera workflow](RGBD_WORKFLOW.md) to select depth-only navigation or native RGB-D capture for offline reconstruction.

Every new recording includes [hardware telemetry](HARDWARE_TELEMETRY.md) for CPU/thread allocation, memory/disk pressure, GPU activity and timing correlation.

## Live camera level

The **Camera Level** tab observes `/camera/d455/imu` and shows signed forward/back
and side tilt plus total gravity inclination. It uses a rolling 1.5-second
average, refreshes the display at 10 Hz, and hides angles during motion, invalid
samples, or stale data. There is no tare/zero button that can conceal a mounting
angle. The bullseye rings are scale marks, not calibration acceptance thresholds.

With **Real robot** selected, opening **Camera Level** starts the D455 depth and
IMU driver if the camera is free and no robot launch or recording is active.
Leaving the tab stops only the driver the tab started. An existing D455 stream
stays running. With no machine selected, click **Start camera only** to level
the camera without selecting a robot role. The same button retries a failed
start. **Development / simulation** only observes the topic. If the display
shows dashes during adjustment, hold the camera still for the gravity average.

For leveling without opening drive controls:

```bash
ros2 run robot_run_manager camera_level_gui --start-camera
```

This opens a separate window and starts only the D455 depth/IMU driver if no
camera publisher/driver is already present. Closing the window stops the camera
it started; an existing camera session is left running. Omit `--start-camera` to
observe only. No motor, relay, LiDAR, navigation or command publisher is created
by this viewer. Keep the robot stationary when adjusting the camera. Positive
forward tilt means nose down; both signed axes should approach zero. Gravity
alone does not establish yaw, mounting position or accelerometer bias, and the
viewer does not modify stored mounting transforms.

Physical drive modes now require explicit reset and arming. See the
[command authority and commissioning notes](../../docs/COMMAND_AUTHORITY.md) before running a physical launch.
