import os
from ament_index_python.packages import get_package_share_directory, get_package_prefix, PackageNotFoundError

import launch
# import launch_ros.actions
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():
    # Find the location of the package on your computer
    # The camera package lives in ~/third_party/orbbec_ws/src and is discovered
    # from ~/third_party/orbbec_ws/install after that overlay is sourced.
    try:
        obcam_pkg_path = get_package_share_directory('orbbec_camera')
    except PackageNotFoundError as exc:
        raise RuntimeError(
            'Cannot locate orbbec_camera. First source '
            '~/third_party/orbbec_ws/install/local_setup.zsh (or .bash) '
            'after sourcing ROS Humble.'
        ) from exc
    # Reject stale Orbbec installs from the lab workspace or ~/ros2_ws.
    camera_prefix = os.path.realpath(get_package_prefix('orbbec_camera'))
    desired_prefix = os.path.realpath(os.path.expanduser('~/third_party/orbbec_ws/install'))
    if not (camera_prefix == desired_prefix or camera_prefix.startswith(desired_prefix + os.sep)):
        raise RuntimeError(
            f'orbbec_camera resolves to {camera_prefix}, not {desired_prefix}. '
            'Source /opt/ros/humble first, then the third-party Orbbec '
            'overlay, and finally the lab workspace. Remove old Orbbec '
            'build/install artifacts from the lab workspace if needed.'
        )

    depth_cam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(obcam_pkg_path, 'launch/dabai_dcw.launch.py')),
        condition=IfCondition(LaunchConfiguration('launch_camera')),
        launch_arguments={'camera_name': 'depth_cam',
                          'depth_registration': 'true',
                          'align_mode':'HW'}.items()
    )

    block_node = Node(
        package='block_detector',
        executable='block_detector',
        name='block_detector',
        output='screen'
    )

    rqt_node = Node(
        package='rqt_image_view',
        executable='rqt_image_view',
        name='rqt_image_view',
        output='screen'
    )

    return launch.LaunchDescription([
        DeclareLaunchArgument('launch_camera', default_value='false',
                              description='Set true only if no camera driver is running'),
        depth_cam_launch,
        block_node,
        rqt_node
    ])