# Team workspace migration — 2026-12-01

The August migration outline named `test_ws`; the November report and installed
desktop launcher establish `BigSweepLogic` as the current source. This update
copies its actual working source, including uncommitted changes, onto branch
`chore/team-workspace-2026-12-01` based on `1813aa7`. It does not merge older
`test_ws` or temporary worktree changes over the current robot implementation.
Those sources and all recordings remain intact for comparison.

The prepared worktree is `/home/user/BigSweepLogic_team_update`. It is a review
checkout, not a replacement for the robot's active directory. No desktop launcher
on this machine was reinstalled, no robot process restarted, and no device used.

## Included and excluded

All seven core packages, their tests, packaged maps/configuration/firmware, and
engineering utilities are included. Retained Create messages support legacy
headers; no current CMake target builds the old Create driver implementation.
The obsolete Create bringup refers to absent package `create_driver` and the
metapackage requires that same name, whereas the sweeper package is
`generic_motor_driver`; both unused legacy packages are excluded from this
snapshot and both manager build lists. Source descriptions and existing sweeper
operating launches remain.

OpenNav is still referenced by the optional executor and a conditional simulation
node. Its seven packages are retained under `optional/`, outside the core source
root, rather than labeled unused. The motor manifest's mandatory OpenNav entries
were removed because neither compiled driver executable links them; coverage
users must install and build optional dependencies explicitly.

Source diagnostic tools, vendor licenses and controller protocol references are
included. Captured RealSense mount sessions, EEPROM/calibration sessions, generated
regression outputs, caches, logs, bags and generated active Nav2 YAML are excluded.
Calibration mount/odometry configuration used by the code remains included.
Historical reports may reference recordings outside this clone; those paths are
provenance, not portable input datasets. The source notes are preserved unchanged
under `docs/migration/` and describe their historical state.

## Portable setup changes

Both manager build lists now include commissioning and experimental geometry
packages and exclude removed legacy packages. Desktop generation sets
`ROBOT_WORKSPACE`, defaults to localhost/domain 42, and drops the requirement for a
machine-private DDS file. Operator overrides remain available. Recording storage
defaults to the discovered workspace, with `ROBOT_RUNS_DIR` as an explicit external
path. The current robot's launcher, network settings and existing recordings are
unchanged because all edits are in the separate review worktree.

## Experimental footprint consistency

The existing Nav2 footprint extends to -0.26 m behind the axle; experimental
geometry defaults still used -0.24 m. The snapshot aligns experimental configuration
and Python defaults to -0.26 m, expanding the modeled envelope by 2 cm to match
Nav2. Measured chassis geometry is unchanged. This resolves the existing equality
regression without reducing any clearance envelope.

## Teammate workflow

Each developer clones, installs dependencies, builds locally, and uses a separate
feature branch. Controls changes should identify topic contracts, units, frames,
command ownership and stop/reset semantics; accompany changed behavior with
regressions. Record software test evidence separately from hardware evidence.
Share bags separately with a dataset manifest and source/config revision.

Before switching this machine to the consolidated source, stop the current stack,
review local changes, build fresh, install its launcher intentionally, verify
package prefixes and recording directory, and perform operator-approved mode
checks. Keep older workspaces until build, GUI, bringup and recording parity are
verified. No filesystem cleanup of those workspaces is part of this update.

Validation commands, outcomes and remaining limitations are recorded in
[VALIDATION_TEAM_UPDATE.md](VALIDATION_TEAM_UPDATE.md).

The camera helper uses the same portable DDS defaults as the desktop wrapper.
Python package manifests declare `python3-setuptools` for build dependencies
and retain `ament_python` as their exported build type.
