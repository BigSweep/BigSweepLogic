#!/usr/bin/env bash
set -euo pipefail
calibration_directory="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ ! -t 0 ]]; then
  echo 'Run this calibration in an interactive terminal.' >&2
  exit 1
fi
"${calibration_directory}/.venv/bin/python" - <<'PY'
from pathlib import Path
for entry in Path('/proc').iterdir():
    if not entry.name.isdigit():
        continue
    try:
        command = (entry / 'cmdline').read_bytes().split(b'\0')
    except OSError:
        continue
    if command and command[0].endswith(b'/realsense2_camera_node'):
        raise SystemExit('Stop robot/camera bringup before calibration; driver PID ' + entry.name)
PY
session_directory="${calibration_directory}/sessions/$(date -u +%Y%m%dT%H%M%SZ)"
mkdir -p -- "${session_directory}"
cd -- "${session_directory}"
printf 'Calibration outputs: %s\n' "${session_directory}"
printf 'Keep the camera supported and still until each position is complete.\n'
printf 'At the raw-data prompt, enter: 039222250294\n'
printf 'At the write prompt, enter N. Use the reviewed units-corrected writer afterward.\n'
# Restore terminal state even if the upstream interactive script aborts.
terminal_state="$(stty -g)"
trap 'stty "${terminal_state}"' EXIT
"${calibration_directory}/.venv/bin/python" -u \
  "${calibration_directory}/vendor/rs-imu-calibration.py" -s 039222250294 \
  2>&1 | tee calibration_console.log
