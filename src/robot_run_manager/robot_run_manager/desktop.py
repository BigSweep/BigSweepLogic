# Copyright 2026 jjhollad
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from pathlib import Path
import os
import shlex


ROBOT_RUN_MANAGER_BUILD_PACKAGES = (
    'create_msgs',
    'create_description',
    'generic_motor_driver',
    'create2_demo',
    'robot_run_manager',
    'right_wall_follow',
    'sweeper_geometry',
)


def build_command():
    """Return the package-limited build command used by launch wrappers."""
    packages = ' '.join(ROBOT_RUN_MANAGER_BUILD_PACKAGES)
    return (
        'colcon build --symlink-install --base-paths src '
        f'--packages-select {packages}'
    )


def wrapper_text(workspace):
    """Return the wrapper which builds and prepares the ROS environment."""
    quoted_workspace = shlex.quote(str(workspace))
    return (
        '#!/usr/bin/env bash\n'
        'set -eo pipefail\n'
        f'cd {quoted_workspace}\n'
        'export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp\n'
        'export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}\n'
        f'source {shlex.quote(str(workspace / "tools/ros-local-env.sh"))}\n'
        f'export ROBOT_WORKSPACE={quoted_workspace}\n'
        'export ROBOT_RUN_MANAGER_ACTIVE_NAV2_PARAMS='
        f'{shlex.quote(str(workspace / "run_manager_active_nav2_params.yaml"))}\n'
        'source /opt/ros/humble/setup.bash\n'
        f'{build_command()}\n'
        f'source {shlex.quote(str(workspace / "install/setup.bash"))}\n'
        'exec ros2 run robot_run_manager run_manager_gui\n'
    )


def launcher_text(workspace, executable=None):
    """Return a desktop entry which opens the environment wrapper."""
    if executable is None:
        executable = Path.home() / '.local/bin/robot-run-manager'
    escaped_executable = str(executable).replace('\\', '\\\\').replace('"', '\\"')
    return (
        '[Desktop Entry]\n'
        'Type=Application\n'
        'Version=1.0\n'
        'Name=Robot Run Manager\n'
        'Comment=Build workspace, then open robot mapping and simulation controls\n'
        f'Exec="{escaped_executable}"\n'
        f'Path={workspace}\n'
        'Icon=applications-engineering\n'
        'Terminal=false\n'
        'Categories=Development;Science;\n'
        'StartupNotify=true\n'
    )


def find_workspace():
    """Find the source workspace without importing GUI/runtime dependencies."""
    candidates = []
    configured = os.environ.get('ROBOT_WORKSPACE')
    if configured:
        candidates.append(Path(configured).expanduser())
    current = Path.cwd()
    candidates.extend([current, *current.parents, Path.home() / 'test_ws'])
    for candidate in candidates:
        package = candidate / 'src' / 'robot_run_manager' / 'package.xml'
        if package.is_file():
            return candidate.resolve()
    return Path.home() / 'test_ws'


def main():
    workspace = find_workspace()
    executable = Path.home() / '.local/bin/robot-run-manager'
    executable.parent.mkdir(parents=True, exist_ok=True)
    executable.write_text(wrapper_text(workspace), encoding='utf-8')
    executable.chmod(0o755)
    desktop = Path.home() / 'Desktop'
    desktop.mkdir(parents=True, exist_ok=True)
    launcher = desktop / 'Robot Run Manager.desktop'
    launcher.write_text(
        launcher_text(workspace, executable=executable),
        encoding='utf-8',
    )
    launcher.chmod(0o755)
    compact_launcher = desktop / 'RobotRunManager.desktop'
    compact_launcher.write_text(
        launcher_text(workspace, executable=executable),
        encoding='utf-8',
    )
    compact_launcher.chmod(0o755)
    print(f'Installed desktop launchers: {launcher}, {compact_launcher}')
    return 0
