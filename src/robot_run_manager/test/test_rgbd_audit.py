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

"""Presence checks must flag partial RGB-D captures without overstating validity."""
import sqlite3

from robot_run_manager.rgbd_audit import REQUIRED, audit


def test_audit_distinguishes_present_from_missing_inputs(tmp_path):
    bag = tmp_path / 'bag'
    bag.mkdir()
    with sqlite3.connect(bag / 'bag_0.db3') as connection:
        connection.execute('CREATE TABLE topics (id INTEGER, name TEXT)')
        connection.execute('CREATE TABLE messages (topic_id INTEGER)')
        for index, topic in enumerate(REQUIRED):
            connection.execute('INSERT INTO topics VALUES (?, ?)', (index, topic))
            if topic != '/tf_static':
                connection.execute('INSERT INTO messages VALUES (?)', (index,))
    result = audit(tmp_path)
    assert result['missing_inputs'] == ['/tf_static']
    assert not result['inputs_present']
    with sqlite3.connect(bag / 'bag_0.db3') as connection:
        connection.execute('INSERT INTO messages VALUES (?)', (REQUIRED.index('/tf_static'),))
    assert audit(tmp_path)['inputs_present']


def test_audit_reports_missing_bag_and_unreadable_sqlite(tmp_path):
    assert not audit(tmp_path)['inputs_present']
    (tmp_path / 'bag').mkdir()
    (tmp_path / 'bag' / 'bad.db3').write_text('not sqlite')
    assert audit(tmp_path)['errors']
