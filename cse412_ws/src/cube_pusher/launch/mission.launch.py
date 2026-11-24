"""Start the timed autonomous mission (+ the referee node)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('cube_pusher')
    return LaunchDescription([
        Node(package='cube_pusher', executable='delivery_judge', output='screen',
             parameters=[{'use_sim_time': True}]),
        Node(package='cube_pusher', executable='mission', name='mission', output='screen',
             parameters=[os.path.join(pkg, 'config', 'mission.yaml'), {'use_sim_time': True}]),
    ])
