"""Verify offline profile, including DDS exchange between isolated local processes."""
import json
import os
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parent


def local_environment():
    inherited = dict(os.environ, ROS_LOCALHOST_ONLY='0',
                     CYCLONEDDS_URI='file:///nonexistent/wifi-config.xml')
    result = subprocess.run(
        ['bash', '-c', 'source "$1"; python3 -c "import os,json; print(json.dumps(dict(os.environ)))"',
         'local-env', str(ROOT / 'ros-local-env.sh')],
        env=inherited, check=True, capture_output=True, text=True)
    return json.loads(result.stdout)


def test_local_profile_replaces_inherited_network_dependency():
    env = local_environment()
    assert env['ROS_LOCALHOST_ONLY'] == '0'
    assert env['RMW_IMPLEMENTATION'] == 'rmw_cyclonedds_cpp'
    assert env['CYCLONEDDS_URI'] == (ROOT / 'config/cyclonedds-local.xml').as_uri()


def test_two_process_dds_works_with_loopback_and_no_multicast():
    env = local_environment()
    env['ROS_DOMAIN_ID'] = str(100 + os.getpid() % 50)
    receiver = '''
import rclpy,time
from std_msgs.msg import String
rclpy.init();n=rclpy.create_node('offline_test_receiver');seen=[]
s=n.create_subscription(String,'/offline_profile_test',lambda m:seen.append(m.data),10)
end=time.monotonic()+12
while time.monotonic()<end and 'local-data' not in seen:rclpy.spin_once(n,timeout_sec=.1)
n.destroy_node();rclpy.shutdown()
assert 'local-data' in seen, seen
'''
    sender = '''
import rclpy,time
from std_msgs.msg import String
rclpy.init();n=rclpy.create_node('offline_test_sender');p=n.create_publisher(String,'/offline_profile_test',10)
end=time.monotonic()+4
while time.monotonic()<end:
 p.publish(String(data='local-data'));rclpy.spin_once(n,timeout_sec=.1)
n.destroy_node();rclpy.shutdown()
'''
    child = subprocess.Popen([sys.executable, '-c', receiver], env=env,
                             stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    try:
        subprocess.run([sys.executable, '-c', sender], env=env, check=True,
                       capture_output=True, text=True, timeout=10)
        stdout, stderr = child.communicate(timeout=15)
        assert child.returncode == 0, stdout + stderr
    finally:
        if child.poll() is None:
            child.kill()
            child.communicate()
