# BigSweepLogic

Shared ROS 2 Humble workspace for the BigSweep robot. Target: Ubuntu 22.04,
Python 3.10, ROS 2 Humble, and Gazebo Classic for the existing simulation.
Source, launch files, calibration, maps, firmware, tests, and development tools
live here. Each teammate builds their own installation.

## Packages

| Source | Purpose |
| --- | --- |
| `src/create_robot/create_driver` (`generic_motor_driver`) | Motor UART, relay control, odometry, Nav2/SLAM bringup, sensor processing, maps and firmware |
| `src/create_robot/create_description` | Robot geometry, sensor mounts, meshes and TF description |
| `src/create_robot/create_msgs` | Retained Create interface definitions |
| `src/create2_demo` | Gazebo simulation, exploration coordination and regression tests |
| `src/robot_run_manager` | Desktop GUI, recording, calibration, validation and transfer |
| `src/right_wall_follow` | Dedicated wall-follow controller and commissioning tools |
| `src/sweeper_geometry` | Experimental geometry navigation and independent velocity supervision |
| `optional/opennav_coverage` | Vendored coverage stack, excluded from the default build |
| `tools` | Calibration, sensor diagnostics and controls development utilities |

The legacy Create/Roomba bringup and metapackage were removed. Historical
workspaces, recordings, generated installations, logs and editor backup maps
are excluded. Existing robot workspaces are preserved on the robot computer.
See [migration decisions](docs/TEAM_MIGRATION.md) and the original planning
reports in [docs/migration](docs/migration).

## Clone and build

Start a fresh terminal without another workspace overlay sourced. Install ROS 2
Humble and the standard colcon/rosdep tools first, then:

```bash
git clone https://github.com/BigSweep/BigSweepLogic.git
cd BigSweepLogic
source /opt/ros/humble/setup.bash
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro humble -y
colcon build --symlink-install --base-paths src --parallel-workers 2
source install/setup.bash
export ROBOT_WORKSPACE="$PWD"
```

Resolve dependency errors before building; do not silently skip required
packages. The desktop wrapper uses CycloneDDS, so install
`ros-humble-rmw-cyclonedds-cpp` when using it. Camera dependencies are declared
in the manifests, including the RealSense camera and description packages.
Device drivers, permissions, motor configuration and firmware still require
machine-specific commissioning; cloning source does not configure hardware.

## GUI and existing launch modes

```bash
ros2 run robot_run_manager run_manager_gui
# Optional: installs a launcher pointing to this clone
ros2 run robot_run_manager install_desktop_launcher
```

Select **Development / simulation** on a teammate workstation. The desktop
wrapper defaults to localhost DDS; preserve consistent domain/network settings
when intentionally using multiple computers. It no longer requires a private
`~/.ros/cyclonedds-localhost.xml`. An inherited `CYCLONEDDS_URI` must still refer
to a valid configuration.

Recordings default to this workspace's `runs/` directory. Set `ROBOT_RUNS_DIR`
to an external dataset directory if needed. Transfer recordings separately
using the manager or rsync. See the [manager guide](src/robot_run_manager/README.md).

Existing hardware launch files remain under `generic_motor_driver`:
`complete_robot.launch.py`, `complete_robot_mapping.launch.py`,
`complete_robot_navigation.launch.py`, and `autonomous_exploration.launch.py`.
Review device arguments and the relevant package guide before using hardware.
Arduino relay firmware is under
`src/create_robot/create_driver/arduino/relay_controller/`.

Simulation uses `create2_demo`; see its package launch files and
[src/create_robot/create_driver/README_sim.md](src/create_robot/create_driver/README_sim.md).
The `rectangular_classic_nav2_sim.launch.py` coverage simulation additionally
requires the optional coverage stack below.

## Optional coverage stack

Coverage remains available for existing consumers, without making the base
controls workspace depend on OpenNav/Fields2Cover. The vendored upstream
provenance is in [UPSTREAM_PIN.md](optional/opennav_coverage/UPSTREAM_PIN.md).
To opt in, install its dependencies and build both source roots:

```bash
rosdep install --from-paths src optional/opennav_coverage --ignore-src --rosdistro humble -y
colcon build --symlink-install --base-paths src optional/opennav_coverage --parallel-workers 2
source install/setup.bash
```

This optional configuration is not part of the default build verification.
Consult the vendored README for its additional requirements.

## Team development and verification

Create a branch per task, commit source changes, push it, and open a pull request.
Teammates can work independently; avoid sharing `build/` or `install/` between
machines. After pulling C++ or packaging changes, rebuild and source the result.
Package removals require a fresh installation to avoid stale overlay artifacts.
Use `--base-paths src` consistently so optional source is not discovered by
accident.

```bash
git switch -c controls/my-change
colcon build --symlink-install --base-paths src
source install/setup.bash
colcon test --base-paths src
colcon test-result --verbose
```

See [current validation](docs/VALIDATION_TEAM_UPDATE.md) for the narrower checks actually
run for this snapshot and any limitations. Calibration/diagnostic scripts can
command real hardware; read their instructions before execution.

The experimental geometry mode stays opt-in, disarmed, with turns disabled and
output isolated at `/geometry/checked_cmd_vel`. Building it does not integrate
it into the GUI or qualify it for physical use. Its next steps and stopping
limitations are documented in [sweeper_geometry](src/sweeper_geometry/README.md)
and the November report. Existing GUI/teleop/Nav2 paths retain their current
command ownership.

Physical drive modes now require explicit reset and arming. See the
[command authority and commissioning notes](docs/COMMAND_AUTHORITY.md) before running a physical launch.

For onboard mapping and recording without Wi-Fi or internet, see [Offline operation](docs/OFFLINE_OPERATION.md).
