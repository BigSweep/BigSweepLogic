"""Read-only scan pipeline checks for GUI preflight and stack startup."""
import os
from pathlib import Path


SCAN_TOPICS = ('/scan_raw', '/scan', '/scan_clear')


def local_filter_pids(proc=Path('/proc')):
    """Find this user's actual filter scripts, excluding command-text matches."""
    pids = []
    for entry in proc.iterdir():
        if not entry.name.isdigit():
            continue
        try:
            if entry.stat().st_uid != os.getuid():
                continue
            arguments = (entry / 'cmdline').read_bytes().split(b'\0')
            if any(Path(arg.decode(errors='replace')).name == 'scan_clearer.py'
                   for arg in arguments if arg):
                pids.append(int(entry.name))
        except (OSError, ValueError):
            continue
    return sorted(pids)


def scan_checks(node, stack_active, pids=None):
    pids = local_filter_pids() if pids is None else pids
    checks = [
        (f'Local scan filters: {len(pids)} (PIDs {pids})', len(pids) <= 1, True),
        ('No leftover scan filter outside a managed stack',
         stack_active or not pids, True),
    ]
    for topic in SCAN_TOPICS:
        endpoints = node.get_publishers_info_by_topic(topic)
        checks.append((f'{topic}: {len(endpoints)} publisher(s), maximum one',
                       len(endpoints) <= 1, True))
    return checks


FILTER_PARAMETER_NAMES = [
    'input_topic', 'filtered_topic', 'clearing_topic', 'clearing_margin',
    'stamp_offset_seconds', 'maximum_scan_age',
]


def filter_settings_errors(settings, simulation):
    errors = []
    expected_topics = dict(zip(FILTER_PARAMETER_NAMES[:3], SCAN_TOPICS))
    for key, expected in expected_topics.items():
        if settings.get(key) != expected:
            errors.append(f'{key} must be {expected}, got {settings.get(key)!r}')
    if simulation:
        for key, expected in [('clearing_margin', 0.0), ('stamp_offset_seconds', 0.05)]:
            value = settings.get(key)
            if not isinstance(value, (float, int)) or abs(value - expected) > 1e-6:
                errors.append(f'{key} must be {expected}, got {value!r}')
    value = settings.get('maximum_scan_age')
    if not isinstance(value, (float, int)) or not 0 < value <= 0.5:
        errors.append('maximum_scan_age must be in (0, 0.5] seconds')
    return errors
