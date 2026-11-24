"""SLAM Toolbox mapping. explore:=true drives the scripted route, otherwise use teleop.

Save the map afterwards:
  ros2 run nav2_map_server map_saver_cli -f ~/cse412_ws/src/cube_pusher/maps/arena
  ros2 run cube_pusher fix_map_origin ~/cse412_ws/src/cube_pusher/maps/arena.yaml
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('cube_pusher')
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'sim.launch.py')),
        launch_arguments={'gui': LaunchConfiguration('gui'), 'rviz': LaunchConfiguration('rviz')}.items())
    slam = Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
                output='screen',
                parameters=[os.path.join(pkg, 'config', 'slam_toolbox.yaml'), {'use_sim_time': True}])
    # In Jazzy slam_toolbox is a lifecycle node: it stays "unconfigured" (no /map) until it is
    # configured and activated, which the Nav2 lifecycle manager does automatically.
    slam_manager = Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                        name='lifecycle_manager_slam', output='screen',
                        parameters=[{'use_sim_time': True, 'autostart': True,
                                     'node_names': ['slam_toolbox'], 'bond_timeout': 0.0}])
    explorer = Node(package='cube_pusher', executable='map_explorer', output='screen',
                    parameters=[{'use_sim_time': True}], condition=IfCondition(LaunchConfiguration('explore')))
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('explore', default_value='false'),
        sim,
        TimerAction(period=5.0, actions=[slam]),
        TimerAction(period=7.0, actions=[slam_manager]),
        TimerAction(period=12.0, actions=[explorer]),
    ])
