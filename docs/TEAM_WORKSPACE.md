# Team workspace migration — December 1, 2026

## Source and scope

This update uses `/home/user/BigSweepLogic` as the source snapshot because the
November 3 report and desktop launcher identify it as the active workspace.
The older migration outline's `test_ws` destination is historical. The prepared
Git worktree is `/home/user/BigSweepLogic_team_update`, on
`chore/team-workspace-2026-12-01`. Original workspaces and the installed desktop
launcher are untouched.

The snapshot includes current controls, sensor integration, geometry experiments,
GUI, simulation, maps, calibration and relay firmware. The seven packages under
`src` form the default build. The two obsolete Create/Roomba packages are removed
from this snapshot; Create interfaces and descriptions remain. OpenNav coverage
is retained under `optional`, preserving its license and upstream pin because
existing coverage launch/scripts still use it. Its dependencies are no longer
mandatory dependencies of the generic motor driver, which does not link them.

Generated workspaces and runtime recordings are ignored rather than copied.
Original planning documents are retained under `docs/migration`. Diagnostic
reports and calibration scripts under `tools` are reference material; their
presence does not authorize motor movement.

## Portable operation

The manager records to `<workspace>/runs` unless `ROBOT_RUNS_DIR` is set.
Workspace discovery supports `ROBOT_WORKSPACE`. The desktop wrapper builds all
seven retained packages and avoids requiring a private DDS XML file. Building
`sweeper_geometry` adds no GUI controls or physical command routing.

Use separate task branches and pull requests for controls, perception and GUI
work. Keep calibration and configuration changes reviewable alongside their
measurement evidence. Exchange bag files outside Git. Start from a fresh clone
on teammate machines to avoid stale installed packages from removed source.

## Validation

Validation results are recorded below after checks complete. These checks cover
software and packaging; no robot launch, firmware flashing or motor actuation is
part of this migration.

The experimental rear footprint was extended from -0.24 m to -0.26 m to match
both current Nav2 costmaps. Its YAML, code defaults and guide now agree; this
preserves the larger existing envelope rather than shrinking Nav2 geometry.
The model still requires physical measurement as described in the November report.
The Python package manifests declare the resolvable `python3-setuptools` build
dependency; `ament_python` remains the exported build type. The camera helper
also uses portable DDS defaults consistent with the desktop wrapper.
