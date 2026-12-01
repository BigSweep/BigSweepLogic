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

"""Every shipped RViz view starts with a bounded render rate and simple displays."""
from pathlib import Path

import yaml


def test_shipped_rviz_views_keep_debug_displays_disabled():
    files = list(Path(__file__).parents[2].rglob('*.rviz'))
    assert files
    for path in files:
        manager = yaml.safe_load(path.read_text())['Visualization Manager']
        assert manager['Global Options']['Frame Rate'] == 8, path
        enabled = [display for display in manager['Displays'] if display.get('Enabled')]
        assert sum(d['Class'].endswith('/Path') for d in enabled) <= 1, path
        for display in enabled:
            assert display['Class'].split('/')[-1] in ('Grid', 'Map', 'RobotModel', 'LaserScan', 'Path'), path
            if display['Class'].endswith('/LaserScan'):
                assert display['Decay Time'] == 0
