import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    rosbot_dir = get_package_share_directory('rosbot')
    nav_dir = get_package_share_directory('rosbot_nav')
    arm_dir = get_package_share_directory('rosbot_arm')

    
    map_arg = DeclareLaunchArgument(
        'map', default_value=os.path.join(nav_dir, 'maps', 'Robo_Lab.yaml'))
    params_arg = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(nav_dir, 'params', 'nav2_params.yaml'))
    # Resolve the bundled RViz view through the installed ROS2 package.
    # Supply rviz_config:=/path/to/custom.rviz to use your saved layout.
    default_rviz_config = os.path.join(nav_dir, 'rviz', 'nav2_default_view.rviz')
    rviz_config_arg = DeclareLaunchArgument(
        'rviz_config', default_value=default_rviz_config,
        description='RViz layout file (override for a custom saved view)'
    )
    start_camera_arg = DeclareLaunchArgument(
        'start_camera', default_value='false')
    sensors_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(rosbot_dir, 'launch', 'sensors_launch.py')),
        launch_arguments={'launch_rviz': 'false'}.items())
    # Rewrite the BT path at launch time. Its absolute installed path changes
    # whenever the workspace moves or is renamed; never save it in the YAML.
    portable_nav_params = RewrittenYaml(
        source_file=LaunchConfiguration('params_file'),
        param_rewrites={
            'default_nav_to_pose_bt_xml': os.path.join(nav_dir, 'backup_recovery.xml'),
        },
        convert_types=True,
    )
    nav_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav_dir, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'map': LaunchConfiguration('map'),
            'params_file': portable_nav_params,
            'use_sim_time': 'false',
            # Run Nav2 as separate processes to make the velocity chain
            # unambiguous and lifecycle failures visible in launch logs.
            'use_composition': 'false',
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
    pyramid_manager = Node(
        package='delivery_sequencer', executable='manager_node',
        name='manager_node', output='screen',
        parameters=[os.path.join(
            get_package_share_directory('delivery_sequencer'),
            'config', 'pyramid.yaml')])

    rviz_node = Node(
        package='rviz2', executable='rviz2',
        name='rviz2', output='screen',
        arguments=['-d', LaunchConfiguration('rviz_config')])

    return LaunchDescription([
        map_arg,
        params_arg,
        start_camera_arg,
        rviz_config_arg,
        sensors_launch,
        nav_launch,
        arm_launch,
        cv_node,
        nav_node,
        delivery_node,
        pyramid_manager,
        rviz_node,
    ])