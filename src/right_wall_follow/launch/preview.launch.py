from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    return LaunchDescription([Node(package='right_wall_follow', executable='controller',
        parameters=[os.path.join(get_package_share_directory('right_wall_follow'), 'config', 'controller.yaml')],
        remappings=[('wall_cmd', '/wall_preview/cmd_vel'), ('wall_state', '/wall_preview/state')])])
