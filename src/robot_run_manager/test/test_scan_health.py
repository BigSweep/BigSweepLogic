"""Check duplicate publishers, orphan filters, and live pipeline settings."""
from types import SimpleNamespace

from robot_run_manager.scan_health import (
    filter_settings_errors, local_filter_pids, scan_checks,
)


class Graph:
    def __init__(self, counts):
        self.counts = counts

    def get_publishers_info_by_topic(self, topic):
        return [object()] * self.counts.get(topic, 0)


def failed(checks):
    return [label for label, passed, required in checks if required and not passed]


def test_clean_stopped_pipeline_passes():
    assert not failed(scan_checks(Graph({}), False, pids=[]))


def test_duplicate_filters_and_remote_publishers_fail():
    errors = failed(scan_checks(Graph({'/scan': 2, '/scan_clear': 2}), True, pids=[11, 12]))
    assert len(errors) == 3


def test_single_orphan_filter_fails_before_startup():
    assert failed(scan_checks(Graph({'/scan': 1}), False, pids=[11]))
    assert not failed(scan_checks(Graph({'/scan': 1}), True, pids=[11]))


def test_process_check_ignores_shell_text_matches(tmp_path):
    for pid, arguments in [('11', b'python3\0/path/scan_clearer.py\0--ros-args\0'),
                           ('12', b'bash\0-c\0pgrep -af scan_clearer.py\0')]:
        process = tmp_path / pid
        process.mkdir()
        (process / 'cmdline').write_bytes(arguments)
    assert local_filter_pids(tmp_path) == [11]


def test_stale_clearing_configuration_and_topic_loop_fail():
    settings = dict(input_topic='/scan_raw', filtered_topic='/scan',
                    clearing_topic='/scan_clear', clearing_margin=0.0,
                    stamp_offset_seconds=0.05, maximum_scan_age=0.5)
    assert not filter_settings_errors(settings, simulation=True)
    settings['clearing_margin'] = 0.05
    assert any('clearing_margin' in error for error in filter_settings_errors(settings, True))
    settings['input_topic'] = '/scan'
    assert any('input_topic' in error for error in filter_settings_errors(settings, True))
