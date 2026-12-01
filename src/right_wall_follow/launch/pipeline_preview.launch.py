from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    root = get_package_share_directory('right_wall_follow')
    config = os.path.join(root, 'config', 'pipeline.yaml')
    return LaunchDescription([
        Node(package='right_wall_follow', executable='controller',
             parameters=[os.path.join(root, 'config', 'controller.yaml')]),
        Node(package='right_wall_follow', executable='mission.py'),
        Node(package='nav2_velocity_smoother', executable='velocity_smoother',
             name='velocity_smoother', parameters=[config],
             remappings=[('cmd_vel', 'selected_cmd'), ('cmd_vel_smoothed', 'smoothed_cmd')]),
        Node(package='nav2_collision_monitor', executable='collision_monitor',
             name='collision_monitor', parameters=[config]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='wall_lifecycle_manager', parameters=[{'autostart': True,
             'node_names': ['velocity_smoother', 'collision_monitor']}])])
