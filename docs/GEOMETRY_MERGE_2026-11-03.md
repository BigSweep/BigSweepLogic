# GUI workspace reconciliation, 2026-11-03

Authoritative workspace for desktop Robot Run Manager: /home/user/BigSweepLogic.
Pre-existing uncommitted changes preserved; no entire driver or GUI package replaced.
Pre-edit geometry copies: /home/user/geometry_merge_backup_20261103.

Confirmed dimensions: drive radius .112 m, separation .57 m; chassis x=[-.24,.72],
y=[-.305,.305], z=[.02,.58] relative to ground-projected axle midpoint.
base_link is .112 m above base_footprint. LiDAR scan center (.10,0,.955);
D455 housing glass-plane midpoint (.20,0,.928). Existing sensor orientation retained.
Caster, brush and IMU axle-relative positions preserved as prior model assumptions.

Updated hardware and demo Xacros, vendor camera mount, native Classic SDF,
Nav2 rear envelope and saved active GUI configuration. Existing driver defaults
already match confirmed drive dimensions; its newer encoder/safety logic retained.
Simulator uses .224 m wheel diameter. Classic native SDF body inertia uses a uniform
box approximation at existing 25 kg; mass distribution is unmeasured. Other model
inertia values remain approximate. Classic SDF has no D455 depth plugin: geometry
and frames are available but simulated depth obstacles are not validated.

The separate right_wall_follow prototype is copied and included in desktop and
GUI rebuild scripts. Only preview launch files are supplied. Existing autonomous
controllers and GUI buttons are preserved; no operational wall-follow mode added.
Preview READMEs copied from earlier workspace include historical absolute paths;
use this workspace and its normal install instead of install_wall for GUI work.

Validation: five affected packages built; 61 targeted geometry/camera/sensor tests
passed. gz sdf -k accepts native SDF; demo URDF converted to SDF. No physical
processes or velocity commands launched. Dynamic Gazebo behavior and depth simulation
remain unvalidated. Restart GUI/simulation after rebuilding. Historical bag replay
may intentionally prefer the geometry captured with the recording.

Run from /home/user/BigSweepLogic:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 pkg prefix create_description
ros2 pkg prefix generic_motor_driver
ros2 pkg prefix create2_demo
# All should resolve beneath /home/user/BigSweepLogic/install.
# Isolated, disabled preview only:
ROS_DOMAIN_ID=89 ros2 launch right_wall_follow pipeline_preview.launch.py
```

Final validation: 43 further demo scan, GUI recording snapshot and existing follower
tests passed, plus four C++ and one Python prototype test. Final five-package
symlink build passed. All four checked package prefixes resolve under GUI workspace.
Headless paused Gazebo on private domain 89 loaded native model with diff-drive
plugin confirming separation .57 and diameter .224; no command was published.
The first direct-SDF smoke omitted launch placeholder substitution and failed the
plugin; corrected smoke substituted __CMD_VEL_TOPIC__ as the launch does, and loaded.
Gazebo did not exit promptly on TERM; timeout cleanup required forced termination.
No dynamic tracking, GUI interaction or simulated depth validation is claimed.
Existing CMake Gazebo PkgConfig warning and URDF contact-value formatting warnings
remain. Robot Run Manager was not restarted automatically because existing processes
may be in use; close and reopen desktop shortcut to load the updated installation.
