"""Starts the arm bridge, the cup detector and the mission node (nothing else).

The base bringup (wheels, /odom, lidar, camera) must already be running - see README.md.
  ros2 launch cup_stacker stack_launch.py
  ros2 launch cup_stacker stack_launch.py start_vision:=false     (if cv4cups is already running)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('cup_stacker'), 'config', 'stack.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('start_vision', default_value='true'),
        DeclareLaunchArgument('start_arm', default_value='true'),
        DeclareLaunchArgument('params_file', default_value=cfg),
        Node(package='cup_stacker', executable='arm_bridge', name='arm_bridge', output='screen',
             condition=IfCondition(LaunchConfiguration('start_arm'))),
        Node(package='cup_stacker', executable='cup_vision', name='cup_vision', output='screen',
             condition=IfCondition(LaunchConfiguration('start_vision'))),
        Node(package='cup_stacker', executable='stack', name='cup_stacker', output='screen',
             parameters=[LaunchConfiguration('params_file')]),
    ])
