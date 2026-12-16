"""One command: lidar + camera + arm bridge + cup detector + mission node.

  ros2 launch cup_stacker all_launch.py
Then, to run:   ros2 service call /cup_stacker/start std_srvs/srv/Trigger
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share = get_package_share_directory('cup_stacker')
    inc = lambda name, args=None: IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', name)),
        launch_arguments=(args or {}).items())
    return LaunchDescription([
        DeclareLaunchArgument('start_camera', default_value='true'),
        inc('sensors_launch.py', {'start_camera': LaunchConfiguration('start_camera')}),
        inc('stack_launch.py'),
    ])
