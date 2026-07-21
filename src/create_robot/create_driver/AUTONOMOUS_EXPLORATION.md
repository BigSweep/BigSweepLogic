# Autonomous Exploration

The autonomous exploration launch starts SLAM Toolbox, Nav2, the 1.0 m
right-wall follower, mapping-progress monitor, frontier selector, and exploration
supervisor as one coordinated system.

## Start

### Real robot

```bash
source /opt/ros/humble/setup.bash
cd ~/BigSweepLogic
source install/setup.bash
ros2 launch generic_motor_driver autonomous_exploration.launch.py
```

### Local simulation

```bash
source /opt/ros/humble/setup.bash
cd ~/BigSweepLogic
source install/setup.bash
ros2 launch generic_motor_driver autonomous_exploration_sim.launch.py
```

The simulation starts Gazebo, the rectangular robot, SLAM, Nav2, and the same
exploration behaviors used on the real robot. In Robot Run Manager, select
either **Real Robot** or **Local Simulation**, run Preflight, and then press
**Start Autonomous Exploration**; the manager selects the matching launch.
If a Manager simulation is already running, exploration attaches to its SLAM
and Nav2 stack and leaves that simulation running when exploration is stopped.

The supervisor remains in `STARTUP` until fresh LiDAR, map diagnostics, TF,
the frontier planner, the wall-follower service, and Nav2 are available. It then
starts with right-wall following. Joystick commands retain the highest
`twist_mux` priority.

Useful overrides:

```bash
ros2 launch generic_motor_driver autonomous_exploration.launch.py \
  wall_clearance:=1.0 \
  wall_speed:=0.20 \
  minimum_new_area:=0.50 \
  expected_traversal_speed:=0.12 \
  maximum_traversal_timeout:=1800.0
```

## Controls

```bash
# Pause or resume autonomous behavior.
ros2 service call /exploration_supervisor/set_paused \
  std_srvs/srv/SetBool "{data: true}"

# Stop or restart exploration.
ros2 service call /exploration_supervisor/set_enabled \
  std_srvs/srv/SetBool "{data: false}"

# Stop both autonomous command sources immediately.
ros2 service call /exploration_supervisor/set_emergency_stop \
  std_srvs/srv/SetBool "{data: true}"
```

The supervisor emergency stop cancels Nav2 and disables wall following. It is
not a hardware power-disconnect and does not block higher-priority joystick
commands. Use the robot's physical emergency stop for personnel safety.

Inspect behavior state with:

```bash
ros2 topic echo /exploration_supervisor/status
ros2 topic echo /mapping_progress_monitor/status
ros2 topic echo /frontier_selector/status
ros2 topic echo /opencv_hallway_mapping_driver/status
```

## Frontier traversal allowance

The supervisor uses the global path length reported by the frontier selector:

```text
allowance = path length / expected speed * 2.0
```

The result is bounded between 60 and 1,800 seconds. Long paths therefore get a
longer allowance. Separately, navigation is considered stalled if Nav2's
distance remaining does not improve by 0.15 m for 45 seconds.

## Commissioning sequence

1. Start with drive wheels raised. Confirm `/scan`, `/map`, TF, and all four
   status topics update. Exercise pause, resume, and emergency-stop services.
2. Still raised, confirm only one autonomous command source is active during
   wall/Nav2 transitions by monitoring `/cmd_vel` and the mux input topics.
3. On the floor in a clear test area, set `wall_speed:=0.10`. Confirm the robot
   holds approximately 1.0 m right-wall clearance and turns left safely at an
   obstruction.
4. Use a small environment to confirm `MAPPING_STALLED` disables wall commands
   before Nav2 begins, and that a failed goal is blacklisted.
5. Increase speed gradually only after reviewing recorded status, `/cmd_vel`,
   odometry, map, and Nav2 path data from the preceding test.

Do not perform the first full-stack test around people, stairs, drop-offs, or
unprotected equipment.
