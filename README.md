# BigSweepLogic

ROS 2 workspace for the BigSweep robot demos. This repository is intentionally a single clean colcon workspace: clone it, install dependencies, build it, source it, and run the physical or simulation bringups.

The old nested workspace snapshots were not kept in this export. The active demos now live under `src/create_robot`, with maps, RViz configs, worlds, Arduino firmware, and coverage demo paths packaged inside `generic_motor_driver`.

## Repository Layout

```text
src/create_robot/
  create_bringup/        Create/Roomba bringup helpers
  create_description/    Robot meshes, URDF, and xacro descriptions
  create_driver/         BigSweep motor, relay, Nav2, SLAM, coverage, sim demos
  create_msgs/           Create message definitions
  create_robot/          Metapackage
```

Key packaged assets:

- `src/create_robot/create_driver/maps/`
- `src/create_robot/create_driver/demo_paths/`
- `src/create_robot/create_driver/rviz/`
- `src/create_robot/create_driver/worlds/`
- `src/create_robot/create_driver/arduino/relay_controller/`

## Target System

- Ubuntu 22.04
- ROS 2 Humble
- Gazebo Classic for simulation demos

## Setup

```bash
source /opt/ros/humble/setup.bash
cd ~/BigSweepLogic
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

If `rosdep` reports unavailable packages, install the matching Humble apt packages manually. Common packages used by these demos include Nav2, SLAM Toolbox, RPLidar, robot_localization, joy, teleop_twist_joy, twist_mux, RViz, xacro, and Gazebo ROS.

## Physical Robot Demos

Basic robot bringup:

```bash
ros2 launch generic_motor_driver complete_robot.launch.py
```

Mapping with LiDAR, joystick, relay controller, SLAM Toolbox, and optional Nav2:

```bash
ros2 launch generic_motor_driver complete_robot_mapping.launch.py
```

Autonomous right-wall and frontier exploration:

```bash
ros2 launch generic_motor_driver autonomous_exploration.launch.py
```

See `src/create_robot/create_driver/AUTONOMOUS_EXPLORATION.md` for behavior,
safety controls, tuning, and the staged commissioning procedure.

Saved-map navigation:

```bash
ros2 launch generic_motor_driver complete_robot_navigation.launch.py
```

Cleaning preview using the packaged `FullSBMap` and demo coverage path:

```bash
ros2 launch generic_motor_driver cleaning_preview.launch.py
```

Cleaning bringup using Nav2:

```bash
ros2 launch generic_motor_driver cleaning_bringup.launch.py
```

Hardware device paths are launch arguments:

```bash
ros2 launch generic_motor_driver complete_robot_mapping.launch.py \
  relay_dev:=/dev/ttyACM0 \
  lidar_dev:=/dev/lidar \
  joy_dev:=/dev/input/js0
```

## Simulation Demos

```bash
ros2 launch generic_motor_driver classic_nav2_sim.launch.py
ros2 launch generic_motor_driver rectangular_classic_nav2_sim.launch.py
```

The simulation guide has more tuning details:

```text
src/create_robot/create_driver/README_sim.md
```

## Maps And Coverage Paths

Packaged maps are installed to:

```bash
$(ros2 pkg prefix generic_motor_driver)/share/generic_motor_driver/maps
```

The default cleaning path CSV is installed to:

```bash
$(ros2 pkg prefix generic_motor_driver)/share/generic_motor_driver/demo_paths/fullsb_center_loop_path.csv
```

You can override either path at launch time:

```bash
ros2 launch generic_motor_driver cleaning_preview.launch.py \
  map:=/path/to/map.yaml \
  coverage_csv_path:=/path/to/center_loop_path.csv
```

## Arduino Relay Firmware

The relay-controller sketch is stored at:

```text
src/create_robot/create_driver/arduino/relay_controller/relay_controller.ino
```

Flash that firmware to the relay Arduino before running the relay controller node.
