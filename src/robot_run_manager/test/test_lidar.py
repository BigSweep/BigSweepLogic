"""Check asynchronous motor control without operating physical hardware."""
from concurrent.futures import Future
from types import SimpleNamespace

from robot_run_manager import lidar


class Client:
    def __init__(self):
        self.ready = True
        self.calls = []

    def service_is_ready(self):
        return self.ready

    def call_async(self, request):
        future = Future()
        self.calls.append(future)
        return future


class Node:
    def __init__(self):
        self.clients = []

    def create_client(self, *args):
        client = Client()
        self.clients.append(client)
        return client

    def create_subscription(self, *args):
        return args


def controller(monkeypatch):
    clock = [100.0]
    monkeypatch.setattr(lidar.time, 'monotonic', lambda: clock[0])
    return lidar.LidarController(Node()), clock


def scans(control):
    for second in range(3):
        control._scan(SimpleNamespace(
            ranges=[1.0], header=SimpleNamespace(
                stamp=SimpleNamespace(sec=second, nanosec=0))))


def awake(control):
    control.tick(True, True)
    control.start_client.calls[-1].set_result(object())
    control.tick(True, True)
    scans(control)
    control.tick(True, True)
    assert control.state == 'AWAKE'


def test_wake_requires_scans_after_service_response(monkeypatch):
    control, clock = controller(monkeypatch)
    control.tick(True, True)
    scans(control)
    control.start_client.calls[-1].set_result(object())
    control.tick(True, True)
    assert control.state == 'WAKING'
    clock[0] += 16
    control.tick(True, True)
    assert control.state == 'FAULT'


def test_idle_sleep_then_demand_during_stop(monkeypatch):
    control, clock = controller(monkeypatch)
    awake(control)
    control.tick(False, True, 1)
    clock[0] += 1.1
    control.tick(False, True, 1)
    control.tick(True, True, 1)
    assert control.state == 'STOPPING'
    assert len(control.start_client.calls) == 1
    control.stop_client.calls[-1].set_result(object())
    control.tick(True, True, 1)
    assert control.state == 'WAKING'
    control.tick(True, True, 1)
    assert len(control.start_client.calls) == 2


def test_service_timeout_and_driver_loss(monkeypatch):
    control, clock = controller(monkeypatch)
    control.tick(True, True)
    future = control.start_client.calls[-1]
    clock[0] += 16
    control.tick(True, True)
    assert control.state == 'FAULT'
    assert future.cancelled()
    control.tick(False, False)
    assert control.state == 'OFFLINE'


def test_active_scan_loss_faults(monkeypatch):
    control, clock = controller(monkeypatch)
    awake(control)
    clock[0] += 4
    control.tick(True, True)
    assert control.state == 'FAULT'


def test_idle_driver_start_stops_motor_without_waking(monkeypatch):
    control, clock = controller(monkeypatch)
    control.tick(False, True)
    assert control.state == 'STOPPING'
    assert not control.start_client.calls
    assert len(control.stop_client.calls) == 1
    control.stop_client.calls[0].set_result(object())
    control.tick(False, True)
    assert control.state == 'ASLEEP'


def test_kill_waits_for_stop_acknowledgement(monkeypatch):
    from robot_run_manager import main
    control, clock = controller(monkeypatch)
    cleaned = []
    scheduled = []
    monkeypatch.setattr(main.QTimer, 'singleShot', lambda delay, callback: scheduled.append(callback))
    window = SimpleNamespace(
        lidar=control, lidar_kill_deadline=105.0, lidar_kill_future=None,
        lidar_label=SimpleNamespace(setText=lambda text: None),
        output=SimpleNamespace(appendPlainText=lambda text: None),
        _run_kill_ros_script=lambda: cleaned.append(True),
    )
    window._stop_lidar_before_kill = lambda: main.RunManagerWindow._stop_lidar_before_kill(window)
    window._stop_lidar_before_kill()
    assert not cleaned
    assert len(control.stop_client.calls) == 1
    control.stop_client.calls[0].set_result(object())
    scheduled.pop()()
    assert cleaned == [True]


def test_kill_proceeds_when_service_unavailable(monkeypatch):
    from robot_run_manager import main
    control, clock = controller(monkeypatch)
    cleaned = []
    messages = []
    window = SimpleNamespace(
        lidar=control, lidar_kill_deadline=99.0, lidar_kill_future=None,
        output=SimpleNamespace(appendPlainText=messages.append),
        _run_kill_ros_script=lambda: cleaned.append(True),
    )
    main.RunManagerWindow._stop_lidar_before_kill(window)
    assert cleaned == [True]
    assert 'unconfirmed' in messages[0]
