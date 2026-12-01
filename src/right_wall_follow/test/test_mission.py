import importlib.util
from pathlib import Path
import time
import rclpy
from geometry_msgs.msg import Twist
from std_srvs.srv import Trigger

spec = importlib.util.spec_from_file_location('mission', Path(__file__).parents[1] / 'scripts/mission.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)

def test_owner_gates():
    rclpy.init(domain_id=89)
    node = module.Mission()
    try:
        assert node.mode == 'IDLE'
        response = node.start(Trigger.Request(), Trigger.Response())
        assert not response.success
        node.wall = ('FOLLOW', time.monotonic())
        assert node.start(Trigger.Request(), Trigger.Response()).success
        assert node.mode == 'WALL_FOLLOW'
        node.command('nav2', Twist())  # inactive zero cannot steal ownership
        node.command('wall', Twist())
        node.tick()
        assert node.mode == 'WALL_FOLLOW'
        node.commands['wall'] = (time.monotonic() - 1, Twist())
        node.epoch = time.monotonic() - 1
        node.tick()
        assert node.mode == 'FAULT'  # no fallback to nav2
        node.gate('NAV2')
        node.commands['nav2'] = (node.epoch - .01, Twist())
        node.epoch -= 1
        node.commands['nav2'] = (node.epoch - .01, Twist())
        node.tick()
        assert node.mode == 'FAULT'
        node.gate('IDLE')
        node.wall = ('FOLLOW', time.monotonic() - 1)
        assert not node.start(Trigger.Request(), Trigger.Response()).success
    finally:
        node.destroy_node()
        rclpy.shutdown()
