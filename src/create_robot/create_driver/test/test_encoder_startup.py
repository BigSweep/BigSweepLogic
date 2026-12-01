"""Run the real driver/EKF against a fake serial device on a private ROS domain."""
from pathlib import Path
import subprocess
import sys

import pytest

ROOT = Path(__file__).resolve().parents[4]


@pytest.mark.parametrize('scenario', ['stationary', 'invalid', 'step', 'fragmented'])
def test_encoder_initialization(scenario, tmp_path):
    result = subprocess.run([
        sys.executable, str(ROOT / 'tools/diagnose_odom_startup.py'),
        '--scenario', scenario, '--assert-fixed',
        '--output', str(tmp_path / (scenario + '.json')),
    ], capture_output=True, text=True, timeout=30)
    assert result.returncode == 0, result.stdout + result.stderr
