from glob import glob
from setuptools import setup

setup(
    name='sweeper_geometry', version='0.1.0', packages=['sweeper_geometry'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/sweeper_geometry']),
        ('share/sweeper_geometry', ['package.xml', 'README.md']),
        ('share/sweeper_geometry/launch', glob('launch/*.launch.py')),
        ('share/sweeper_geometry/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='user', maintainer_email='user@example.com', license='Apache-2.0',
    description='Opt-in geometry navigation and independent velocity supervision',
    tests_require=['pytest'], entry_points={'console_scripts': [
        'geometry_navigator = sweeper_geometry.ros_nodes:navigator_main',
        'velocity_safety = sweeper_geometry.ros_nodes:safety_main',
        'geometry_bag_audit = sweeper_geometry.replay:main',
    ]},
)
