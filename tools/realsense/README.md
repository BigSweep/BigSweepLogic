# D455 on this robot

Inspected 2026-10-27: Ubuntu 22.04.5, ROS 2 Humble, kernel 6.8.0-138-generic.
USB reports Intel D455 (8086:0b5c) on a 5000 Mbit/s USB 3 connection.
Installed and detected: SDK 2.58.4, ROS wrapper 4.58.4, serial 039222250294,
firmware 5.17.3.10. Firmware and kernel were not changed.
Base bench test passed: RGB/depth approximately 14.85 FPS at 640x480,
combined IMU approximately 199.64 Hz, camera intrinsics present, and no missing
required streams. Depth p95 age was approximately 16 ms and color 23 ms.
These are local bench results, not a full navigation-load performance guarantee.
See `stream_check.json` and `hardware_test.log` for the measured evidence.
The optional aligned-depth/point-cloud test also passed after enabling 2x depth
filter decimation: cloud approximately 14.67 Hz with about 66,000 points per
frame and p95 age about 41 ms. Full-density clouds were received unreliably in
this setup, so the lighter configuration is the supported starting point.
See `stream_check_pointcloud.json` and `hardware_test_pointcloud.log`.

## Installation

Run `./install_d455.sh` in a local terminal and authenticate with sudo. A desktop
shortcut named "Install RealSense D455 drivers" is also provided. It uses the
existing ROS apt repository for a matching librealsense2 and realsense2_camera
SDK/wrapper, plus the description, image viewers, and pointcloud-to-laserscan.
It installs upstream USB permission rules if none already exist, then reloads
udev. It does not upgrade the OS, replace the kernel, or flash camera firmware.
Installation may update its explicitly requested ROS packages/dependencies.
Reconnect the camera after installation if permissions have not taken effect.

The ROS SDK package includes `realsense-viewer` and `rs-enumerate-devices` under
`/opt/ros/humble/bin`; no second SDK repository is needed. Do not open the viewer
and ROS camera driver simultaneously. Avoid mixing separately installed SDKs.

## Hardware verification

```bash
source /opt/ros/humble/setup.bash
rs-enumerate-devices
realsense-viewer
```

Verify device name, serial, firmware, USB type, depth and RGB. Close the viewer.
Use the enumerated serial to pin the camera when multiple RealSense devices
are connected. Firmware changes should be considered only against the installed
SDK's supported firmware list, with the camera on a stable connection.

## Start and verify ROS streams

From the workspace:

```bash
./tools/realsense/start_d455.sh serial_no:=_039222250294
```

The Desktop shortcut **RealSense D455 camera** runs the same start command.
The standalone launch starts only the camera, not motors/navigation. It matches
the Run Manager's CycloneDDS/domain settings. Default streams are 640x480 at
15 FPS, color and depth, plus gyro/accelerometer combined by interpolation into
an IMU topic. Point clouds and depth-to-color alignment are initially disabled.
Internal camera transforms are published; no guessed robot mount is published.

In a second terminal, use the same environment:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42} ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-1}
python3 tools/realsense/check_d455_streams.py \
  --seconds 15 --output tools/realsense/stream_check.json
ros2 topic list -t
ros2 run rqt_image_view rqt_image_view
```

Select `/camera/d455/color/image_raw` and `/camera/d455/depth/image_rect_raw`.
Use best-effort/sensor-data QoS in viewers if required. The check script reports
received rates, unique timestamps, message age, calibration intrinsics, and valid
depth fraction without saving camera images. Missing streams, low received rates, stale data, invalid intrinsics, or empty
depth/cloud data fail the check. Rate thresholds assume this supplied 15 FPS
configuration (images >=10 Hz, IMU >=50 Hz, cloud >=5 Hz).

For aligned RGB/depth and a point cloud:

```bash
./tools/realsense/start_d455.sh align_depth:=true enable_pointcloud:=true
```

Stop the previous camera launch with Ctrl+C first. Point-cloud mode enables
frame synchronization and 2x depth decimation to reduce CPU/transport load; the
generated cloud has about one quarter as many points. RGB and raw depth
images remain 640x480 in the verified configuration. Check CPU load and latency
before raising image resolution/rate. Our earlier runs already showed controller
deadline misses; camera processing adds work. Typical topics also include
`/camera/d455/aligned_depth_to_color/image_raw` and
`/camera/d455/depth/color/points`; confirm names in `ros2 topic list -t`.

## Mounting and robot transform

Mount rigidly with an unobstructed view, suitable tilt for floor/obstacle coverage,
and strain relief on the USB cable. Keep the supplied USB 3 cable or equivalent.
Measure camera mounting pose relative to the axle-ground `base_footprint` frame:
x forward, y left, z up; roll/pitch/yaw in radians. Measure to the driver's camera
reference frame, rather than assuming the front face or an optical origin is the
same point. Use the D455 mechanical drawing/description to account for offsets.

The driver publishes `d455_link` and its optical frames. Publish exactly one
robot-to-camera mount transform, either in the URDF or using the optional launch
arguments (all six must be explicitly supplied):

```
publish_mount_tf:=true parent_frame:=base_footprint
mount_x:=<measured> mount_y:=<measured> mount_z:=<measured>
mount_roll:=<measured> mount_pitch:=<measured> mount_yaw:=<measured>
```

These are placeholders, not runnable numeric values. Do not publish a second
mount transform once the URDF owns it. Validate in RViz with fixed frame
`base_footprint`: walls seen by the depth cloud should agree with lidar, and the
floor should be at the expected height. The SDK reported that factory IMU calibration is unavailable on this camera
and defaults are being used. The IMU therefore requires calibration/bias checks
and a verified mounting transform before use by the EKF; it does not independently provide absolute
position/heading. No EKF input or Nav2 costmap has been changed by this setup.

## Recommended integration order

1. Verify stable RGB, depth, camera info, and IMU streams with no robot motion.
2. Measure and verify the camera mounting transform; check depth against a target
   at known distance and check floor/wall alignment with lidar.
3. Record a short dedicated camera bag before adding the images to routine GUI
   recordings. Raw RGB/depth data is large. The existing GUI recorder has not
   automatically been expanded to record camera image topics.
4. Enable point clouds and add a separate camera observation source to the local
   costmap voxel layer, retaining lidar. Configure measured robot/floor height
   rejection and conservative usable depth range; test obstacles at different
   heights in a controlled route before autonomous use. Do not republish this as
   `/scan` or create another scan_clearer pipeline.
5. If an IMU change is desired, compare camera gyro, existing IMU, and encoder yaw
   while stationary and during measured turns; then choose calibrated EKF inputs.
6. Visual odometry is a separate optional integration. A D455 depth driver alone
   does not provide robot odometry or fix the known saved-map/world mismatch.

The saved-map corridor corner mismatch identified on October 13 should still be
corrected and validated; adding a camera does not resolve inconsistent map geometry.

## Camera-only dedicated recording

With the camera running, in a terminal with the same ROS network environment:

```bash
ros2 bag record -o "$HOME/d455_bench_bag" \
  /camera/d455/color/image_raw /camera/d455/color/camera_info \
  /camera/d455/depth/image_rect_raw /camera/d455/depth/camera_info \
  /camera/d455/imu /tf /tf_static /diagnostics
```

Use a new bag output directory each time. Record aligned depth or points only
when enabled and needed. The command above does not include motor/lidar topics;
normal navigation comparisons should use a deliberately integrated recording
configuration. GUI recordings now include D455 RGB, decimated depth, point clouds, combined
IMU, raw gyro/accel samples, calibration info, and available aligned depth.
Local costmap output/updates are included for obstacle debugging. Topics record
only while published; recording does not enable alignment or extra streams.
Restart Robot Run Manager and begin a new recording to use the updated list.

## Official references

- https://github.com/realsenseai/realsense-ros
- https://github.com/realsenseai/librealsense/blob/master/doc/distribution_linux.md
- https://github.com/realsenseai/librealsense/releases


## Installed robot mount (2026-10-27)

Both active robot xacros share create_description/urdf/d455_mount.urdf.xacro.
Measurements: sensor glass 0.100 m ahead of lidar center, housing center 0.025 m
below it, forward and level. Lateral housing center is assumed centered (y=0).
The front-of-sensors measurement is interpreted as the glass plane; if measured
at the aluminum face instead, x differs by 0.1 mm.
The reference is chassis-aligned because the real laser frame has 180-degree yaw.
Using the installed vendor D455 model, d455_link is at (0.09545, 0.0475, -0.025)
relative to the lidar center in robot axes. Relative to base_footprint it is
(0.09545, 0.0475, 0.325); relative to base_link x is 0.20745.
The nonzero y is the vendor left-depth-sensor origin, not a sideways housing mount.

Integrated physical bringups now start the camera automatically. For camera-only
bench checks use tools/realsense/start_d455.sh serial_no:=_039222250294 on one line.
Leave publish_mount_tf:=false:
robot_state_publisher now supplies the mount; a second publisher would conflict.
The live driver supplies calibrated internal TF. Demo Gazebo uses nominal internal
frames, and Classic simulation enables d455_nominal_extrinsics:=true.
Camera housing/frames are modeled in simulation; simulated RGB/depth/IMU streams
are not added by this mount change. Physical Nav2/EKF integration is described below.
Restart robot_state_publisher/Gazebo after rebuilding to load the new description.


## Physical Nav2, IMU, and optional Arduino integration

The physical rectangular_robot, complete_robot_mapping, complete_robot_navigation,
autonomous_exploration, and cleaning_bringup launches use these defaults:

- use_relay:=false: neither relay_controller nor relay button bindings start.
  The missing /dev/ttyACM0 check is advisory in Robot Run Manager preflight.
  Re-enable the board with use_relay:=true and, if needed, relay_dev:=/dev/....
- use_d455:=true: automatically starts serial _039222250294 with decimated 15 Hz
  point clouds and combined 200 Hz IMU. Do not separately launch a second camera.
- use_d455_imu:=true (OPT IN; default is false after the live bias check):
  EKF selects ekf_d455.yaml. The D455 publishes no absolute
  orientation; only angular velocity contributes to planar yaw rate. All three
  gyro axes are enabled in the sensor frame so robot_localization can rotate
  optical -Y into chassis +Z, then two_d_mode constrains chassis roll/pitch.
  Acceleration and orientation are not fused. Vendor covariance is retained.
- use_d455_imu:=false: keeps depth obstacle input but selects wheel-only EKF
  when the relay is disabled. With relay enabled, selects the legacy MPU EKF.
- use_d455:=false: disables camera launch and the depth costmap layer; selects
  legacy MPU EKF if use_relay=true, otherwise wheel-only EKF.
- use_sim_time:=true: never starts physical D455; retains simulation EKF config.
  Simulation depth layer stays disabled because simulated depth is not available.
- ekf_params_file remains an explicit override; if supplied, its IMU topic/masks
  take precedence over the automatic mode selection.

Example (starts the physical robot stack; use the usual supervised startup):

```bash
ros2 launch generic_motor_driver complete_robot_navigation.launch.py use_relay:=false
```

Nav2: physical bringups enable an independent d455_obstacle_layer in the local
costmap, using /camera/d455/depth/color/points (PointCloud2). The existing lidar
layer and global map/lidar inputs are retained. Height window is 0.08–1.5 m above
odom ground, marking range is 0.6–3.0 m, clearing rays extend to 3.5 m, with a 0.5 s
expected update interval. Voxel height is 16 * 0.10 m. This does not detect drops,
overhangs above that window, or objects in the camera's blind region.
A separate layer prevents horizontal lidar clearing from erasing low depth
obstacles. The shared base YAML leaves this layer disabled for simulation/direct
consumers; the physical mapping/navigation launches enable it via RewrittenYaml.
Missing/stale camera clouds make the active costmap non-current; test by covering
or disconnecting the camera with the robot stationary before a supervised run.

Validation completed in isolated ROS domain 89 with synthetic inputs and the
actual Nav2 controller/costmap, robot_state_publisher and robot_localization:
optical gyro input corresponding to +0.20 rad/s chassis yaw yielded about
+0.196 rad/s fused yaw, and a 0.20 m high point-cloud obstacle at x=2 m was marked
lethal while lidar clearing was active. No motor node was started. Re-run using:

```bash
python3 tools/realsense/test_robot_sensor_integration.py
```

Live hardware follow-up is recorded below. Physical floor/lidar alignment and
controlled obstacle insertion/removal remain pending. For additional checks:

1. Restart Robot Run Manager/stack, run preflight, then start one physical stack.
2. Check /camera/d455/imu and /camera/d455/depth/color/points rates, and TF from
   base_footprint to d455_depth_optical_frame and d455_imu_optical_frame.
3. Keep the robot stationary for 30–60 s; measure gyro mean/noise and temperature
   drift. Factory IMU calibration was reported unavailable. Do not assume the
   factory defaults remove bias; use use_d455_imu:=false during validation if needed.
4. Place a low obstacle outside the footprint in view; verify it appears in the
   local costmap, clears when removed, and floor/chassis points do not become
   obstacles. Check loss-of-cloud behavior while stationary.
5. In a supervised slow turn, compare gyro sign/yaw rate with encoder odometry
   and verify the depth cloud aligns with lidar in RViz before autonomous runs.

References:
- https://github.com/realsenseai/realsense-ros (IMU combination, covariance, frames)
- https://github.com/cra-ros-pkg/robot_localization/blob/humble-devel/doc/configuring_robot_localization.rst
- https://github.com/ros-navigation/navigation2/blob/humble/nav2_costmap_2d/plugins/voxel_layer.cpp


## Live follow-up 2026-10-27

Report: mounted_test_20261027T190254Z/report.json (60 seconds).
One camera instance streamed without camera errors after competing camera/test
processes were cleared. RGB received 12.93 Hz, decimated depth/cloud 14.99 Hz,
IMU 199.60 Hz. P95 ages: RGB 40 ms, depth 37 ms, cloud 36 ms, IMU 2.8 ms.
The real driver TF chain matches the URDF mounting origin. In the stationary
reference test, real eligible cloud points were marked lethal in the Nav2 local
costmap (38,973 eligible points on lethal cells). This was a camera-only layer
check with lidar layer disabled; no motor node was launched by the test.
A prior GUI Start Robot stack was stopped to remove a competing camera instance.
A current color snapshot is saved beside the report.

Gyro concern: chassis yaw mean -0.0065523 rad/s, standard deviation 0.0060655
rad/s; apparent bias corresponds to -22.53 degrees/minute if stationary.
First/second-half means were -0.0065647/-0.0065399 rad/s. The live EKF consumed
the gyro and reproduced the bias (-0.0065558 rad/s mean), proving the input path
but making uncorrected fusion unsuitable. Mean acceleration magnitude was
9.067 m/s^2; acceleration is not fused. Factory IMU calibration is still missing.
No bias or factory calibration has been written based on this single sample.

Updated physical defaults: use_relay:=false use_d455:=true use_d455_imu:=false.
Depth obstacles remain active, EKF defaults to wheel-only with relay disabled.
The D455 gyro integration remains available as explicit use_d455_imu:=true
for calibration/validation; do not rely on it for autonomous navigation until
stationary bias/temperature stability and turn response are validated.
The reusable bench test now refuses an already-running RealSense driver and
cleans up complete child process groups. Stop robot/camera bringup first:

```bash
python3 tools/realsense/test_mounted_d455.py --seconds 60
```


IMU recheck, 2026-10-27 19:45 UTC: 60 s live sample received 199.56 Hz IMU,
p95 age 3.5 ms, zero camera errors. Chassis yaw mean -0.0060118 rad/s
(-20.67 deg/min), std 0.0046558 rad/s; gravity magnitude ~9.047 m/s^2.
That run received no EKF output. A fresh 20 s run at 19:47 UTC verified EKF
output at 50 Hz (1,000 samples), reproducing gyro bias ~-0.0062942 rad/s.
Raw yaw bias in the second run was -0.0062975 rad/s (-21.65 deg/min).
Root cause of initial missing EKF output was not established. Stationary bias
remains unacceptable for uncorrected fusion; use_d455_imu defaults false.
Reports: mounted_test_20261027T194538Z/report.json and
mounted_test_20261027T194713Z/report.json. No bias calibration was applied.


## IMU calibration performed (supersedes missing-intrinsics status above)

Session imu_calibration/sessions/20261027T201033Z contains all six-position
samples, original fitted parameters, corrected EEPROM table and SDK readback.
Custom intrinsic calibration was written to camera 039222250294. The official
sample writer needed a rad/s-to-deg/s conversion for gyro bias in this SDK's
EEPROM format; this was corrected and independently read back. Accelerometer
calibration coefficients were preserved. Fit mean acceleration norm: 9.805331
m/s^2; independent position-6 check: 9.913744 m/s^2 (pose-dependent residual).
The 20 s corrected stationary check measured gyro optical means
[0.0004346, 0.0003398, 0.0000341] rad/s, reducing the chassis-yaw-equivalent
bias magnitude from roughly 0.006 to 0.000340 rad/s (~1.17 deg/min).
This does not imply zero drift or validate temperature stability. Camera was
still in calibration position 6, not remounted at its URDF pose. Gyro fusion
remains disabled pending upright, warmup and turning validation. No robot motor
node was started by calibration or this corrected motion check.


UPRIGHT CALIBRATION VERIFICATION
60 s live ROS test: mounted_test_20261027T202408Z/report.json.
IMU 199.60 Hz; EKF 3,000 samples at 50 Hz; yaw mean -0.00032156 rad/s
(~-1.105 deg/min), first/second-half means -0.000382/-0.000261 rad/s.
Acceleration magnitude 9.78387 m/s^2. The missing-calibration warning is gone.
Some pitch-axis variation remained (std 0.0135 rad/s); a 30 s motion-only repeat
confirmed low mean gyro bias on all axes, yaw-equivalent ~-0.000477 rad/s
(-1.64 deg/min), acceleration magnitude 9.79013 m/s^2, with pitch-axis variation
still present. This may be sensor noise/vibration; no hardware fault established.
Compared with ~21–22 deg/min before calibration, stationary bias is much lower,
but is not zero. No further bias corrections were applied. Gyro fusion remains
off pending remounting and physical turn-direction/rate checks. No motor node
was started by either verification test.
