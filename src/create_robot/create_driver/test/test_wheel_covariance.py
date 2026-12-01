"""Check covariance publication and ROS parameter transactions using a PTY only."""
import os
from pathlib import Path
import pty
import select
import signal
import subprocess
import time
from types import SimpleNamespace

from ament_index_python.packages import get_package_prefix
import numpy as np
import pytest
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rcl_interfaces.srv import GetParameters, SetParametersAtomically
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
import yaml

ROOT = Path(__file__).resolve().parents[4]
CONFIG = ROOT / 'src/create_robot/create_driver/config/wheel_odometry_covariance.yaml'
EXE = Path(get_package_prefix('generic_motor_driver')) / 'lib/generic_motor_driver/generic_motor_driver'
POSE = 'odom_pose_covariance_diagonal'
TWIST = 'odom_twist_covariance_diagonal'


@pytest.fixture(scope='module')
def live_driver(tmp_path_factory):
    directory = tmp_path_factory.mktemp('wheel_covariance')
    master, slave = pty.openpty()
    port = os.ttyname(slave)
    assert port.startswith('/dev/pts/')
    environment = dict(os.environ, ROS_DOMAIN_ID='96', ROS_LOCALHOST_ONLY='1')
    environment.pop('CYCLONEDDS_URI', None)
    log = open(directory / 'driver.log', 'w+')
    process = subprocess.Popen([str(EXE), '--ros-args', '--params-file', str(CONFIG),
                                '-p', 'dev:=' + port, '-p', 'publish_tf:=false'],
                               env=environment, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    context = Context()
    rclpy.init(context=context, domain_id=96)
    node = rclpy.create_node('wheel_covariance_probe', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    messages = []
    subscription = node.create_subscription(Odometry, '/odom', messages.append, qos_profile_sensor_data)
    setter = node.create_client(SetParametersAtomically, '/generic_motor_driver/set_parameters_atomically')
    getter = node.create_client(GetParameters, '/generic_motor_driver/get_parameters')
    client = SimpleNamespace(
        services_are_ready=lambda: setter.service_is_ready() and getter.service_is_ready(),
        get_parameters=lambda names: getter.call_async(GetParameters.Request(names=names)),
    )
    def wait(predicate, seconds=5):
        deadline = time.monotonic() + seconds
        while not predicate() and time.monotonic() < deadline:
            os.write(master, b'$MAll:16901305,-16741602,0,0#\r\n')
            while select.select([master], [], [], 0)[0]:
                os.read(master, 4096)
            executor.spin_once(timeout_sec=.02)
        if not predicate():
            log.flush();log.seek(0)
            pytest.fail('Driver response timeout: ' + log.read())
    def set_values(parameters):
        future = setter.call_async(SetParametersAtomically.Request(parameters=[p.to_parameter_msg() for p in parameters]))
        wait(future.done)
        return future.result().result
    try:
        wait(lambda: bool(messages) and client.services_are_ready())
        yield SimpleNamespace(node=node, messages=messages, client=client, wait=wait, set_values=set_values)
    finally:
        executor.shutdown();node.destroy_node();rclpy.shutdown(context=context)
        try:os.killpg(process.pid, signal.SIGINT)
        except ProcessLookupError:pass
        try:process.wait(timeout=5)
        except subprocess.TimeoutExpired:os.killpg(process.pid, signal.SIGKILL);process.wait()
        os.close(master);os.close(slave);log.close()


def test_shared_yaml_defaults_have_no_cross_correlations(live_driver):
    defaults = yaml.safe_load(CONFIG.read_text())['generic_motor_driver']['ros__parameters']
    message = live_driver.messages[-1]
    for name, values in [(POSE, message.pose.covariance), (TWIST, message.twist.covariance)]:
        matrix = np.asarray(values).reshape(6, 6)
        np.testing.assert_allclose(matrix, np.diag(defaults[name]))
        assert np.linalg.eigvalsh(matrix).min() > 0


def test_independent_live_covariance_updates(live_driver):
    pose = [.01, .02, .03, .04, .05, .06]
    twist = [.001, .002, .003, .004, .005, .006]
    result = live_driver.set_values([Parameter(POSE, value=pose), Parameter(TWIST, value=twist)])
    assert result.successful, result.reason
    live_driver.wait(lambda: np.allclose(live_driver.messages[-1].pose.covariance, np.diag(pose).flatten())
                     and np.allclose(live_driver.messages[-1].twist.covariance, np.diag(twist).flatten()))
    changed_pose = [.02] * 6
    result = live_driver.set_values([Parameter(POSE, value=changed_pose)])
    assert result.successful
    live_driver.wait(lambda: np.allclose(live_driver.messages[-1].pose.covariance, np.diag(changed_pose).flatten()))
    np.testing.assert_allclose(live_driver.messages[-1].twist.covariance, np.diag(twist).flatten())


@pytest.mark.parametrize('bad', [
    [.01] * 5, [.01] * 7, [0.] * 6, [-.01] * 6,
    [float('nan')] * 6, [float('inf')] * 6, [1] * 6, 'invalid',
])
def test_invalid_update_rejects_both_parameters_atomically(live_driver, bad):
    before_pose = np.asarray(live_driver.messages[-1].pose.covariance).copy()
    before_twist = np.asarray(live_driver.messages[-1].twist.covariance).copy()
    count = len(live_driver.messages)
    result = live_driver.set_values([Parameter(POSE, value=[.3] * 6), Parameter(TWIST, value=bad)])
    assert not result.successful
    assert result.reason
    live_driver.wait(lambda: len(live_driver.messages) > count + 2)
    np.testing.assert_array_equal(live_driver.messages[-1].pose.covariance, before_pose)
    np.testing.assert_array_equal(live_driver.messages[-1].twist.covariance, before_twist)
    future = live_driver.client.get_parameters([POSE, TWIST])
    live_driver.wait(future.done)
    np.testing.assert_array_equal(future.result().values[0].double_array_value, np.diag(before_pose.reshape(6, 6)))
    np.testing.assert_array_equal(future.result().values[1].double_array_value, np.diag(before_twist.reshape(6, 6)))


def test_invalid_startup_covariance_fails_before_opening_serial(tmp_path):
    path = tmp_path / 'invalid.yaml'
    path.write_text(yaml.safe_dump({'generic_motor_driver': {'ros__parameters': {POSE: [.01] * 5}}}))
    result = subprocess.run([str(EXE), '--ros-args', '--params-file', str(path),
                             '-p', 'dev:=/not/a/real/motor/device'],
                            capture_output=True, text=True, timeout=10,
                            env=dict(os.environ, ROS_DOMAIN_ID='97', ROS_LOCALHOST_ONLY='1'))
    assert result.returncode != 0
    assert 'six finite positive variances' in result.stderr
    assert 'Failed to open' not in result.stderr
