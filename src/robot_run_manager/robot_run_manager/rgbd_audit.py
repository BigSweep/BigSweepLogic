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

"""Check that an RGB-D run actually contains the native reconstruction inputs."""
import json
from pathlib import Path
import sqlite3
import sys


REQUIRED = (
    '/camera/d455/color/image_raw', '/camera/d455/color/camera_info',
    '/camera/d455/depth/image_rect_raw', '/camera/d455/depth/camera_info',
    '/tf_static', '/tf', '/odom',
)


def audit(directory):
    directory = Path(directory)
    counts = {}
    errors = []
    for path in sorted((directory / 'bag').glob('*.db3')):
        try:
            with sqlite3.connect(f'file:{path}?mode=ro', uri=True) as connection:
                for name, count in connection.execute(
                        'SELECT topics.name, COUNT(*) FROM messages '
                        'JOIN topics ON topics.id = messages.topic_id GROUP BY topics.id'):
                    counts[name] = counts.get(name, 0) + count
        except sqlite3.Error as exc:
            errors.append(f'{path.name}: {exc}')
    missing = [topic for topic in REQUIRED if not counts.get(topic)]
    result = {'required_topic_counts': {topic: counts.get(topic, 0) for topic in REQUIRED},
              'missing_inputs': missing, 'errors': errors,
              'inputs_present': not missing and not errors,
              'note': 'Presence does not validate calibration, image pairing, frame loss, or final map accuracy.'}
    (directory / 'rgbd_audit.json').write_text(json.dumps(result, indent=2) + '\n', encoding='utf-8')
    print('RGB-D input audit: ' + ('inputs present' if result['inputs_present']
                                else 'INCOMPLETE: ' + ', '.join(missing + errors)), flush=True)
    return result


if __name__ == '__main__':
    audit(sys.argv[1])
