import os
from ament_index_python.packages import get_package_share_directory

import launch
# import launch_ros.actions
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():
    # Find the location of the package on your computer

    cv_node = Node(
        package='node',
        executable='cv4cups',
        name='cv4cups',
        output='screen'
    )


    return launch.LaunchDescription([
        cv_node
    ])