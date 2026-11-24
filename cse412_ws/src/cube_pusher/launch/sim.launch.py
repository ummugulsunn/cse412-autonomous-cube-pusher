"""Gazebo Harmonic arena + robot + ROS-Gazebo bridge."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('cube_pusher')
    world = os.path.join(pkg, 'worlds', 'arena.sdf')
    xacro_file = os.path.join(pkg, 'urdf', 'robot.urdf.xacro')
    bridge_cfg = os.path.join(pkg, 'config', 'bridge.yaml')
    rviz_cfg = os.path.join(pkg, 'rviz', 'cube_pusher.rviz')

    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')
    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    gz_args = PythonExpression([
        "'-r -v 2 ", world, "' if '", gui, "' == 'true' else '-r -s --headless-rendering -v 2 ", world, "'"])

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items())

    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
               output='screen')

    spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-name', 'pusher_bot', '-topic', 'robot_description',
                            '-x', '-2.4', '-y', '-1.4', '-z', '0.01', '-Y', '0.0'])

    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
                  parameters=[{'config_file': bridge_cfg, 'use_sim_time': True}])

    rviz_node = Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_cfg],
                     parameters=[{'use_sim_time': True}], condition=IfCondition(rviz))

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Gazebo GUI (false = headless)'),
        DeclareLaunchArgument('rviz', default_value='false'),
        gazebo, rsp, spawn, bridge, rviz_node,
    ])
