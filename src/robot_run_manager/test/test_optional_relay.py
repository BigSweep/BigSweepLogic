"""An absent optional Arduino must not block an otherwise healthy robot."""
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

from robot_run_manager.main import RunManagerWindow


def test_preflight_passes_without_arduino(tmp_path):
    window = SimpleNamespace(
        _cancel_scan_preflight=Mock(), _machine_selected=lambda: True,
        _is_real_robot_role=lambda: True, workspace=tmp_path,
        _check_ros_package=lambda name: True, autonomy_workspace=None,
        _scan_checks=lambda: [], output=Mock(), _update_controls=Mock(),
        ros_node=SimpleNamespace(get_publishers_info_by_topic=lambda topic: []),
        statusBar=lambda: Mock(),
    )
    original_exists = Path.exists
    def exists(path):
        if str(path) == '/dev/ttyACM0':
            return False
        if str(path) in ('/dev/ttyUSB0', '/dev/lidar'):
            return True
        return original_exists(path)
    with patch.object(Path, 'exists', exists), patch('shutil.which', return_value='/bin/tool'), \
            patch('shutil.disk_usage', return_value=SimpleNamespace(free=20 * 1024**3)):
        RunManagerWindow.run_preflight(window)
    assert window.preflight_passed
    lines = [call.args[0] for call in window.output.appendPlainText.call_args_list]
    assert any('Optional relay' in line and '[WARN]' in line for line in lines)
    assert 'Preflight PASSED.' in lines
