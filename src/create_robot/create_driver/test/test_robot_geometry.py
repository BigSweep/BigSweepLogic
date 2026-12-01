"""Verify axle and collision geometry agree across the real and demo models."""
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import pytest
import yaml


SRC = Path(__file__).resolve().parents[3]


@pytest.mark.parametrize('model', [
    'create_robot/create_description/urdf/rectangular_robot.urdf.xacro',
    'create2_demo/urdf/rectangular_robot.urdf.xacro',
])
def test_axle_origin_and_measured_body_fit_footprint(model):
    description = subprocess.check_output(['xacro', str(SRC / model)], text=True)
    robot = ET.fromstring(description)
    def origin(joint):
        return [float(v) for v in robot.find(f"joint[@name='{joint}']/origin").get('xyz').split()]
    base = origin('base_footprint_joint')
    left = origin('left_rear_wheel_joint')
    right = origin('right_rear_wheel_joint')
    laser = origin('laser_joint')
    assert base[0] + left[0] == pytest.approx(0.0)
    assert base[0] + right[0] == pytest.approx(0.0)
    assert left[1] + right[1] == pytest.approx(0.0)
    assert left[1] - right[1] == pytest.approx(0.57)
    assert base[0] + laser[0] == pytest.approx(0.10)
    chassis = robot.find("link[@name='base_link']/collision")
    center = [float(v) for v in chassis.find('origin').get('xyz').split()]
    size = [float(v) for v in chassis.find('geometry/box').get('size').split()]
    assert size == pytest.approx([0.96, 0.61, 0.56])
    assert base == pytest.approx([0, 0, 0.112])
    assert base[2] + center[2] - size[2]/2 == pytest.approx(0.02)
    assert base[2] + laser[2] == pytest.approx(0.955)
    rear = base[0] + center[0] - size[0] / 2
    front = base[0] + center[0] + size[0] / 2
    assert rear == pytest.approx(-0.24)
    assert front == pytest.approx(0.72)
    for filename in ('nav2_params.yaml', 'nav2_params_sim.yaml'):
        config = yaml.safe_load((SRC / 'create_robot/create_driver/config' / filename).read_text())
        for name in ('local_costmap', 'global_costmap'):
            polygon = yaml.safe_load(config[name][name]['ros__parameters']['footprint'])
            assert min(x for x, y in polygon) <= rear + 1e-9
            assert max(x for x, y in polygon) >= front
            assert min(y for x, y in polygon) <= -size[1] / 2
            assert max(y for x, y in polygon) >= size[1] / 2


@pytest.mark.parametrize('model,nominal', [
    ('create_robot/create_description/urdf/rectangular_robot.urdf.xacro', False),
    ('create2_demo/urdf/rectangular_robot.urdf.xacro', True),
])
def test_d455_measured_mount_and_tf_ownership(model, nominal):
    robot = ET.fromstring(subprocess.check_output(['xacro', str(SRC / model)], text=True))
    def xyz(name):
        return [float(v) for v in robot.find(f"joint[@name='{name}']/origin").get('xyz').split()]
    laser = xyz('laser_joint')
    reference = xyz('d455_mount_reference_joint')
    assert [reference[i] - laser[i] for i in range(3)] == pytest.approx([0.100, 0, -0.027])
    screw = xyz('d455_joint')
    link = xyz('d455_link_joint')
    camera = [reference[i] + screw[i] + link[i] for i in range(3)]
    assert [camera[i] - laser[i] for i in range(3)] == pytest.approx([0.09545, 0.0475, -0.027])
    assert robot.find("joint[@name='d455_joint']/origin").get('rpy') == '0 0 0'
    assert (robot.find("link[@name='d455_depth_optical_frame']") is not None) == nominal
    if nominal:
        assert robot.find("joint[@name='d455_depth_optical_joint']/origin").get('rpy') is not None


def test_classic_sdf_matches_d455_mount():
    model = ET.parse(SRC / 'create_robot/create_description/urdf/rectangular_robot.sdf').getroot().find('model')
    def pose(name):
        return [float(v) for v in model.find(f"link[@name='{name}']/pose").text.split()]
    laser, camera = pose('laser_frame'), pose('d455_link')
    assert laser[:3] == pytest.approx([0.10, 0, 0.843])
    assert [camera[i] - laser[i] for i in range(3)] == pytest.approx([0.09545, 0.0475, -0.027])
    assert camera[3:] == pytest.approx([0, 0, 0])
