# Team update validation

Environment: Ubuntu 22.04.5, ROS 2 Humble, Python 3.10.12. A fresh build/install
space was created in the review checkout; no dependencies were installed and no
hardware or operating GUI was started. Source changes preserve driver calibration
and command wiring. All runtime checks use synthetic data or pseudo-terminals.

Core build:

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --base-paths src --parallel-workers 2
```

Result: seven packages built successfully (38.5 s). Gazebo emits a pre-existing
CMake package-name warning. Optional OpenNav was not built or qualified.

Dependency check: `rosdep check --from-paths src --ignore-src --rosdistro humble`
reported system dependencies satisfied but could not resolve the `ament_python`
key from this machine's rosdep database. The installed ament Python build works.
The Python manifests now declare `python3-setuptools` as their build-tool
dependency while retaining `ament_python` as their exported build type. The
repeated rosdep check resolves all dependencies on this machine. A fresh developer
machine still needs rosdep initialization and dependency installation. This is not a fresh OS installation
test.

GUI behavior: 62 tests passed using `python3 -m pytest
src/robot_run_manager/test` with the three lint modules excluded. The first
combined Python run also collected the manager's lint functions through imports
in the geometry suite and reported legacy copyright/format/docstring failures
across the workspace. These remain unresolved; no full lint pass is claimed.

An initial encoder run overlapped a surviving test process after a server restart
on fixed domain 93, making its failure evidence inconclusive. A separate rerun is
required. The geometry regression also exposed a pre-existing mismatch: Nav2 uses
rear extent -0.26 m while the experimental envelope used -0.24 m. The prepared
experimental YAML and defaults now use the existing more conservative -0.26 m
envelope. The measured chassis rear remains -0.24 m. This expands modeled rear
clearance; it does not assert a new physical measurement. The geometry recheck passed after aligning the envelope. The combined colcon
report still contains encoder failures from overlapping runs. A direct rerun
reported 3 passing encoder scenarios and a fragmented-input failure; the harness
is being isolated by unique topic names before further conclusions.

Full legacy lint is separate from scoped behavior verification. Software tests provide no
new physical stopping or hardware-readiness evidence.

Final isolated encoder verification: all four scenarios passed in 35.34 s after
unique per-run topic names were added to the PTY diagnostic harness. Logs now
follow the requested output directory. Initial overlapping-run failures are
retained in local /tmp logs and are not represented as driver defects.
GUI behavior: 62 passed. Geometry recheck passed. Optional coverage and full
legacy lint remain outside the successful validation claim.
