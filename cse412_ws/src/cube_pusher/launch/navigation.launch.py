"""Saved map + AMCL + Nav2 (planner, RPP controller, behaviours, BT navigator)."""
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
    params = os.path.join(pkg, 'config', 'nav2_params.yaml')
    map_yaml = LaunchConfiguration('map')
    common = [params, {'use_sim_time': True}]

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'sim.launch.py')),
        launch_arguments={'gui': LaunchConfiguration('gui'), 'rviz': LaunchConfiguration('rviz')}.items(),
        condition=IfCondition(LaunchConfiguration('sim')))

    loc = [
        Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
             parameters=common + [{'yaml_filename': map_yaml}]),
        Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen', parameters=common),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_localization',
             output='screen', parameters=[{'use_sim_time': True, 'autostart': True,
                                           'node_names': ['map_server', 'amcl']}]),
    ]
    nav = [
        Node(package='nav2_controller', executable='controller_server', output='screen', parameters=common),
        Node(package='nav2_planner', executable='planner_server', name='planner_server', output='screen',
             parameters=common),
        Node(package='nav2_behaviors', executable='behavior_server', name='behavior_server', output='screen',
             parameters=common),
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator', output='screen',
             parameters=common),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_navigation',
             output='screen', parameters=[{'use_sim_time': True, 'autostart': True,
                                           'node_names': ['controller_server', 'planner_server',
                                                          'behavior_server', 'bt_navigator']}]),
    ]
    detector = Node(package='cube_pusher', executable='color_detector', output='screen',
                    parameters=[{'use_sim_time': True}])
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=os.path.join(pkg, 'maps', 'arena.yaml')),
        DeclareLaunchArgument('sim', default_value='true'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        sim,
        TimerAction(period=6.0, actions=loc),
        TimerAction(period=10.0, actions=nav + [detector]),
    ])
