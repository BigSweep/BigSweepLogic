# D455 IMU calibration preparation

Camera: 039222250294. Official script from librealsense v2.58.4, with
pyrealsense2 2.58.4.10922 in a separate Python environment. No ROS package
versions changed. Existing reported motion intrinsics are saved in
pre_calibration_device_info.json; this is an API snapshot, not an EEPROM backup.
The queried matrices are identity with zero bias for both motion sensors.

Stop robot bringup, RealSense Viewer, camera tests and recordings first. Remove
the camera from the robot; use a level surface and a padded square support/box
that can be rotated without pulling the USB cable or loading the glass.

Run in an interactive terminal:

```bash
/home/user/BigSweepLogic/tools/realsense/imu_calibration/start_calibration.sh
```

Follow the script's six position prompts. Mounting screw directions:

1. Down; sensors facing outward normally.
2. Left; keep sensors facing outward.
3. Up; sensors facing outward, camera upside down.
4. Right; sensors facing outward.
5. Sensors face down.
6. Sensors face up.

For ambiguous left/right, follow the script's measured alignment indicators.
Wait for each completion message before changing position. This version gathers
1,000 accelerometer samples per position. Its selected 63 Hz stream can take
about 16 seconds of collection plus stabilization, longer than the older PDF's
example. Do not assume a timed 3–4 second hold is sufficient.

At the raw-data prompt enter `039222250294`; preserve both accel and gyro files.
At the camera-write prompt enter `N` initially. Review calibration.json, console
residuals/rank, corrected acceleration norm and gyro offsets. The tool writes
local results even when the camera write is declined. If valid, recompute from
saved samples using the same official script's `-i` option and write the results.
No camera calibration has been written during preparation.

After writing, reconnect the camera and repeat stationary/warmup checks; keep
robot gyro fusion disabled until bias and turn-response checks pass. Remount in
the measured pose before using the URDF transform for navigation.

Sources:
- https://www.realsenseai.com/wp-content/uploads/2020/07/IMU_Calibration_Tool_for_Intel_RealSense-Depth_Cameras_Whitepaper.pdf
- https://github.com/realsenseai/librealsense/tree/v2.58.4/tools/rs-imu-calibration


## Gyro unit correction required with this SDK

During the first write/readback, SDK v2.58.4 returned gyro offsets smaller than
measured by a factor of 180/pi. The official collector measures rad/s but its
DM-v2 EEPROM writer did not convert them to deg/s. The SDK parser converts the
stored gyro bias from deg/s to rad/s (see vendor/ds-calib-parsers.cpp).
Therefore do not write directly from the upstream interactive tool. Enter N,
then review and use write_calibration_units_fixed.py on the saved session.
The corrected writer keeps calibration.json values in measured rad/s and
converts only the gyro EEPROM encoding. It leaves accelerometer results intact.
It checks encoding offline and verifies gyro offsets through SDK readback.

```bash
.venv/bin/python write_calibration_units_fixed.py sessions/SESSION
# After reviewing the dry-run values:
.venv/bin/python write_calibration_units_fixed.py sessions/SESSION --write
```

The six-position session 20261027T201033Z collected 6,000 accel readings and
3,161 gyro readings. Corrected mean acceleration magnitude across positions was
9.805331 m/s^2. The calibration was written, then the gyro unit correction was
written and verified through a fresh SDK process. The upstream collector aborted
in native cleanup after printing success; independent readback confirmed the
write, and the separate writer exits normally without active motion streams.
Original data and both write/readback artifacts are preserved in that session.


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
