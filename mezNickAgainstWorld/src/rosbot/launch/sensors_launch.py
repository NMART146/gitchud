from ament_index_python.packages import get_package_share_directory, get_package_prefix, PackageNotFoundError
import launch
import launch_ros.actions
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
import os
def generate_launch_description():
    # Find the location of the package on your computer
    # The camera package lives in ~/third_party/orbbec_ws/src and is discovered
    # from ~/third_party/orbbec_ws/install after that overlay is sourced.
    try:
        camera_pkg_path = get_package_share_directory('orbbec_camera')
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
    rosbot_pkg_path = get_package_share_directory('rosbot')
    laser_filters_config = os.path.join(rosbot_pkg_path, 'config/lidar_filters_config_a1.yaml')

    lidar = launch_ros.actions.Node(
        package='sllidar_ros2',
        executable='sllidar_node',
        name='sllidar_node',
        # Don't edit the remapping.
        # It is needed for the lidar filter included below.
        parameters=[{
            "serial_port": "/dev/ttyCH341USB0" if os.path.exists("/dev/ttyCH341USB0") else "/dev/ttyCH341USB1", 
            "serial_baudrate": 115200,
            "frame_id": "lidar_frame",
            "angle_compensate": True,
        }],
        remappings=[('scan', 'scan_raw')]
    )


    camera_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(camera_pkg_path, 'launch/dabai_dcw.launch.py')),
            launch_arguments = {"camera_name": "depth_cam", "publish_tf": "true",
                                "depth_registration": "true", "align_mode": "HW"}.items()
    )

    laser_filter = launch_ros.actions.Node(
            package='laser_filters',
            executable='scan_to_scan_filter_chain',
            output='screen',
            parameters=[laser_filters_config],
            remappings=[('scan', 'scan_raw'),
                        ('scan_filtered', 'scan')]
        )

    # TODO: Launch rviz. 

    # Your final returned LaunchDescription includes 
    # a list of all of the nodes, launch files, etc.

    rviz = launch_ros.actions.Node(
        condition=IfCondition(LaunchConfiguration('launch_rviz')),
        package='rviz2',
        executable='rviz2',
        output='screen',
        arguments=[
            "-d", os.path.expanduser('~/b7_ws/rviz_config.rviz')
        ]
    )
    return launch.LaunchDescription([
        DeclareLaunchArgument('launch_rviz', default_value='true'),
        lidar,
        laser_filter,
        camera_launch,
        rviz,
    ])


if __name__ == '__main__':
    # Create a LaunchDescription object
    ld = generate_launch_description()

    ls = launch.LaunchService()
    ls.include_launch_description(ld)
    ls.run()
