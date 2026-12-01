"""Exercise cleanup using only disposable fixture processes."""
import os
from pathlib import Path
import subprocess
import sys


def test_cleanup_preserves_lidar_and_kills_other_node(tmp_path):
    script = Path(__file__).resolve().parents[2] / 'create_robot/create_driver/scripts/kill_robot_stack.sh'
    children = [subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(60)', name])
                for name in ('rplidar_node', 'nav2_fixture', 'scan_clearer.py', 'gazebo_truth_relay.py', 'realsense2_camera_node')]
    lidar_process, other, scan_filter, truth_relay, camera = children
    # Restrict discovery to fixture PIDs; never enumerate real ROS processes.
    pgrep = tmp_path / 'pgrep'
    pgrep.write_text(
        '#!/usr/bin/python3\n'
        'import re, sys\n'
        f'fixtures = {[(child.pid, name) for child, name in zip(children, ("rplidar_node", "nav2_fixture", "scan_clearer.py", "gazebo_truth_relay.py", "realsense2_camera_node"))]!r}\n'
        'for pid, name in fixtures:\n'
        '    if re.search(sys.argv[2], name): print(pid)\n')
    pgrep.chmod(0o755)
    environment = dict(os.environ, PATH=str(tmp_path) + ':' + os.environ['PATH'], PRESERVE_LIDAR='1')
    try:
        result = subprocess.run(['bash', str(script)], env=environment,
                                capture_output=True, text=True, timeout=10, check=True)
        assert 'retaining lidar driver' in result.stdout
        assert lidar_process.poll() is None
        assert other.wait(timeout=3) == -9
        assert scan_filter.wait(timeout=3) == -9
        assert truth_relay.wait(timeout=3) == -9
        assert camera.wait(timeout=3) == -9
    finally:
        for child in children:
            if child.poll() is None:
                child.terminate()
            child.wait(timeout=3)
