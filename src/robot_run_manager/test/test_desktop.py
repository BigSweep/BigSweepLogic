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

from robot_run_manager.desktop import build_command, launcher_text, wrapper_text


def test_launcher_sources_workspace():
    workspace = Path('/tmp/example workspace')
    text = launcher_text(workspace, Path('/tmp/example launcher'))
    assert text.startswith('[Desktop Entry]\n')
    assert 'Exec="/tmp/example launcher"' in text
    wrapper = wrapper_text(workspace)
    assert 'set -eo pipefail' in wrapper
    assert "cd '/tmp/example workspace'" in wrapper
    assert 'export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp' in wrapper
    assert 'export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}' in wrapper
    assert 'export ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-1}' in wrapper
    assert "export ROBOT_WORKSPACE='/tmp/example workspace'" in wrapper
    assert 'CYCLONEDDS_URI=' not in wrapper
    assert 'sweeper_geometry' in build_command()
    assert 'right_wall_follow' in build_command()
    assert 'create_bringup' not in build_command()
    assert (
        "ROBOT_RUN_MANAGER_ACTIVE_NAV2_PARAMS="
        "'/tmp/example workspace/run_manager_active_nav2_params.yaml'"
    ) in wrapper
    assert 'source /opt/ros/humble/setup.bash' in wrapper
    assert build_command() in wrapper
    assert '--packages-select' in wrapper
    assert '/tmp/example workspace/install/setup.bash' in wrapper
    assert 'ros2 run robot_run_manager run_manager_gui' in wrapper
