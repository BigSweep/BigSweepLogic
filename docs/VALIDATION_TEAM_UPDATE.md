# Team update validation

Environment: Ubuntu 22.04.5, ROS 2 Humble, Python 3.10.12. A fresh build/install
space was created in the review checkout. No dependencies were installed and no
physical hardware or operating GUI was started. Runtime checks use synthetic
data or pseudo-terminals. The existing robot workspace and launcher are intact.

## Build and dependencies

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --base-paths src --parallel-workers 2
rosdep check --from-paths src --ignore-src --rosdistro humble
```

All seven core packages built successfully: first build 38.5 s, final incremental
build 3.05 s. Gazebo emitted an existing CMake package-name warning on the fresh
build. The dependency check passes after replacing the unresolvable
`ament_python` build-tool dependency with `python3-setuptools`; the exported
build type remains `ament_python`. This verifies installed dependencies on this
machine, rather than installation onto a fresh OS. Optional OpenNav was not built.

## Behavior checks

Manager functional tests: **62 passed** in the final run, using
`QT_QPA_PLATFORM=offscreen python3 -m pytest src/robot_run_manager/test -q` with
`test_copyright.py`, `test_flake8.py` and `test_pep257.py` excluded explicitly.

Encoder startup: **4 passed** in 35.34 s after topic isolation, using
`python3 -m pytest src/create_robot/create_driver/test/test_encoder_startup.py -q`.
The harness runs the driver and EKF against PTYs, remaps observations and command
input to unique per-run topics, and writes logs beside the requested report.
Initial runs overlapped surviving tests on fixed domain 93 and received each
other's observations. Those failures are inconclusive about driver behavior;
the final isolated checks retain the original assertions.

The footprint regression exposed a pre-existing mismatch between Nav2's -0.26 m
rear extent and the experimental -0.24 m extent. YAML and Python defaults now use
-0.26 m, preserving the larger Nav2 envelope. This is a modeled clearance change,
not a new chassis measurement. The geometry recheck passes.

Final registered behavior check:

```bash
# Fresh shell; source Humble and this workspace's install first.
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=98 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
unset CYCLONEDDS_URI
colcon test --base-paths src \
  --packages-select generic_motor_driver create2_demo right_wall_follow sweeper_geometry \
  --ctest-args -R '^(test_|mission_test|core_test)' --pytest-args -q
colcon test-result --verbose
```

The final run passed: **208 reported checks, 0 errors, 0 failures, 0 skipped**.
All four selected packages completed their tests. Counts from
`colcon test-result` include CTest wrappers and their underlying Python cases;
they should not be interpreted as unique scenario counts.

## Limits

An earlier combined Python run also collected imported lint functions and
reported existing copyright, formatting and docstring failures across the
workspace. Full legacy lint remains unresolved; the checks above are scoped
behavior checks and do not claim a full `colcon test` pass. Optional coverage,
fresh-OS dependency installation, desktop GUI interaction and physical hardware
commissioning remain unverified. Software results provide no new physical
stopping or hardware-readiness evidence.
