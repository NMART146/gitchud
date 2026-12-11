import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    rosbot_dir = get_package_share_directory('rosbot')
    nav_dir = get_package_share_directory('rosbot_nav')
    arm_dir = get_package_share_directory('rosbot_arm')
    cv_dir = get_package_share_directory('node')

    
    map_arg = DeclareLaunchArgument(
        'map', default_value=os.path.join(nav_dir, 'maps', 'Robo_Lab.yaml'))
    params_arg = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(nav_dir, 'params', 'nav2_params.yaml'))
    start_camera_arg = DeclareLaunchArgument(
        'start_camera', default_value='false')
    sensors_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(rosbot_dir, 'launch', 'sensors_launch.py')),
        launch_arguments={'launch_rviz': 'false'}.items())
    cv_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(cv_dir, 'launch', 'cv_launch.py')
        )
    )
    nav_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav_dir, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'map': LaunchConfiguration('map'),
            'params_file': LaunchConfiguration('params_file'),
            'use_sim_time': 'false',
            'log_level': 'info',
        }.items())
    arm_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(arm_dir, 'launch', 'arm_launch.py')))

    cv_node = Node(
        package='node', executable='cv4cups',
        name='cv4cups', output='screen')
    nav_node = Node(
        package='nav_manager', executable='nav_manager',
        name='nav_manager', output='screen')
    delivery_node = Node(
        package='delivery_sequencer', executable='sequencer',
        name='sequencer', output='screen')
    rviz_node = Node(
        package='rviz2', executable='rviz2',
        name='rviz2', output='screen')

    return LaunchDescription([
        map_arg,
        params_arg,
        start_camera_arg,
        sensors_launch,
        nav_launch,
        arm_launch,
        cv_launch,
        cv_node,
        nav_node,
        delivery_node,
        rviz_node,
    ])