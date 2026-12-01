# Configuring wheel odometry measurement covariance

The physical driver exposes two independent ROS parameters:

| Parameter | Order | Units |
|---|---|---|
| `odom_pose_covariance_diagonal` | x, y, z, roll, pitch, yaw | m² for the first three; rad² for the last three |
| `odom_twist_covariance_diagonal` | vx, vy, vz, roll rate, pitch rate, yaw rate | (m/s)² for the first three; (rad/s)² for the last three |

Each parameter requires exactly six finite, strictly positive **double** values.
Use decimal values in YAML/CLI arrays. Short/long arrays, integer arrays, zero,
negative values, NaN and infinity are rejected. The published 6×6 matrices have
these values on their diagonals and zero off-diagonal terms. These are variances,
not standard deviations: square a measured standard deviation before using it.

Default file: `config/wheel_odometry_covariance.yaml`. Its provisional values
retain the previous diagonal magnitudes (1e-5) while removing the unsupported
perfect correlations between X, Y and yaw. These defaults are not calibrated
noise estimates. No values were inferred from the single 1 m trial.

All physical driver bringups load this shared file. To persist tuning, edit the
source YAML and rebuild/install, or supply a separate file to your bringup:

```bash
ros2 launch generic_motor_driver rectangular_robot.launch.py \
  wheel_covariance_file:=/absolute/path/to/wheel_odometry_covariance.yaml
```

The same argument is available in generic_motor_driver, complete_robot,
complete_robot_mapping, complete_robot_navigation, autonomous_exploration and
cleaning_bringup launches. The YAML node key is `generic_motor_driver`.

Inspect values and units on a running driver:

```bash
ros2 param get /generic_motor_driver odom_pose_covariance_diagonal
ros2 param get /generic_motor_driver odom_twist_covariance_diagonal
ros2 param describe /generic_motor_driver odom_twist_covariance_diagonal
```

Live updates are supported; a valid value appears in subsequent odometry
messages. This example simply re-applies the provisional twist defaults:

```bash
ros2 param set /generic_motor_driver odom_twist_covariance_diagonal \
  '[0.00001, 0.00001, 0.00001, 0.00001, 0.00001, 0.00001]'
```

For a coordinated pose/twist change, use ROS's `set_parameters_atomically`
service. If either covariance is invalid, neither matrix changes. A runtime
update is not automatically written back to YAML and does not survive restart.
Parameter events are recorded by the existing recorder. Recording snapshots
also include the shared YAML and live node parameter dumps.

Current EKF modes consume wheel **velocity**, not encoder-derived position.
Consequently the twist covariance is the relevant wheel measurement weighting
for the EKF; changing pose covariance alone will not tune that weighting. Avoid
adding encoder pose as an independent observation of the same encoder data.

The raw driver publishes the configured matrices; it does not model distance-
dependent pose uncertainty. The EKF separately propagates its estimate covariance.
Process-noise settings, gyro covariance/fusion and motor command scaling were not
changed by this feature.

Validation uses the real C++ driver with a pseudo-terminal on an isolated ROS
domain: defaults, separate live updates, atomic rejection and invalid startup
configuration. No physical hardware or robot motion is required.
