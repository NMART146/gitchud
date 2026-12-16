"""Lidar + lidar filter + Orbbec camera (copied from the old rosbot package so nothing else is needed)."""
import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def camera(context):
    try:
        path = get_package_share_directory('orbbec_camera')
    except PackageNotFoundError:
        raise RuntimeError('orbbec_camera not found: source ~/third_party/orbbec_ws/install/setup.zsh')
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(path, 'launch', 'dabai_dcw.launch.py')),
        launch_arguments={'camera_name': 'depth_cam', 'publish_tf': 'false',
                          'depth_registration': 'true', 'align_mode': 'HW'}.items())]


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('cup_stacker'), 'config', 'lidar_filters.yaml')
    port = '/dev/ttyCH341USB0' if os.path.exists('/dev/ttyCH341USB0') else '/dev/ttyCH341USB1'
    lidar = Node(package='sllidar_ros2', executable='sllidar_node', name='sllidar_node',
                 parameters=[{'serial_port': port, 'serial_baudrate': 115200, 'frame_id': 'lidar_frame',
                              'angle_compensate': True, 'use_sim_time': False}],
                 remappings=[('scan', 'scan_raw')])
    filt = Node(package='laser_filters', executable='scan_to_scan_filter_chain', output='screen',
                parameters=[cfg, {'use_sim_time': False}],
                remappings=[('scan', 'scan_raw'), ('scan_filtered', 'scan')])
    return LaunchDescription([
        DeclareLaunchArgument('start_camera', default_value='true'),
        lidar, filt,
        OpaqueFunction(function=camera, condition=IfCondition(LaunchConfiguration('start_camera'))),
    ])
