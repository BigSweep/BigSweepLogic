"""Ensure shutdown reaches an orphan even after its launch parent exits."""
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from types import SimpleNamespace

from PyQt5.QtCore import QProcess
from robot_run_manager.main import RunManagerWindow


def test_force_cleanup_reaches_child_after_parent_exit(tmp_path):
    marker = tmp_path / 'child_pid'
    code = (
        'import subprocess,sys; from pathlib import Path; '
        'p=subprocess.Popen([sys.executable,"-c","import time; time.sleep(60)"]); '
        f'Path({str(marker)!r}).write_text(str(p.pid))'
    )
    parent = subprocess.Popen(['setsid', '--', sys.executable, '-c', code])
    child = None
    try:
        parent.wait(timeout=5)
        child = int(marker.read_text())
        assert os.getpgid(child) == parent.pid
        process = SimpleNamespace(_manager_pgid=parent.pid,
                                  state=lambda: QProcess.NotRunning)
        RunManagerWindow._kill_if_running(process)
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline:
            stat = Path(f'/proc/{child}/stat')
            if not stat.exists() or stat.read_text().split()[2] == 'Z':
                break
            time.sleep(0.02)
        else:
            raise AssertionError('Launch child survived process-group cleanup')
    finally:
        if child:
            try:
                os.kill(child, signal.SIGKILL)
            except ProcessLookupError:
                pass
        if parent.poll() is None:
            parent.kill()
        parent.wait(timeout=3)
