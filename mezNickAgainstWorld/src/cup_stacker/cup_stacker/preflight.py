"""Read-only environment check. Run it first; it never moves anything.

  ros2 run cup_stacker preflight
"""
import math
import time

import rclpy

from .mission import DEFAULTS
from .ros_io import RobotIO, spin_in_background

NAV2_HINTS = ('velocity_smoother', 'controller_server', 'bt_navigator', 'planner_server', 'amcl',
              'behavior_server', 'teleop', 'joy')


def line(ok, text, hint=''):
    print(f'[{"OK  " if ok else "FAIL"}] {text}' + (f'\n       -> {hint}' if (hint and not ok) else ''))


def main():
    rclpy.init()
    io = RobotIO('preflight', DEFAULTS)
    spin_in_background(io)
    print('sampling for 4 s ...')
    time.sleep(4.0)
    n_odom, n_scan, n_det = io._odom_n, io._scan_n, io._det_n
    line(n_odom > 10, f'/odom: {n_odom / 4:.0f} Hz', 'the base bringup is not running or /odom has a different name')
    line(n_scan > 5, f'/scan: {n_scan / 4:.0f} Hz', 'start the lidar (rosbot sensors_launch.py) - the lidar guard is skipped without it')
    img = [n for n, _ in io.get_topic_names_and_types() if n.endswith('/color/image_raw')]
    line(bool(img), f'camera image topic: {img[0] if img else "none"}', 'start the Orbbec camera')
    line(n_det > 0, f'cup detections: {n_det} in 4 s (0 is fine if no red cup is in view)')
    subs = [i.node_name for i in io.get_subscriptions_info_by_topic(io.p['cmd_vel_topic']) if i.node_name != 'preflight']
    pubs = [i.node_name for i in io.get_publishers_info_by_topic(io.p['cmd_vel_topic']) if i.node_name != 'preflight']
    line(bool(subs), f'{io.p["cmd_vel_topic"]} is listened to by: {", ".join(subs) or "nobody"}',
         'nothing will move. Run base_test probe and tell me which topic the base controller subscribes to.')
    line(not pubs, f'other publishers on {io.p["cmd_vel_topic"]}: {", ".join(pubs) or "none"}',
         'stop those nodes (Nav2 velocity_smoother, teleop, joy ...) or they fight this program')
    arm_subs = [i.node_name for i in io.get_subscriptions_info_by_topic('/joint_control')]
    line(bool(arm_subs), f'/joint_control is listened to by: {", ".join(arm_subs) or "nobody"}',
         'start the arm bridge: ros2 launch cup_stacker stack_launch.py')
    clash = [n for n in io.get_node_names() if any(h in n for h in NAV2_HINTS)]
    line(not clash, f'Nav2/teleop nodes running: {", ".join(clash) or "none"}',
         'not required and can interfere. Do not launch full_system_launch.py together with this package.')
    pose = io.world_pose()
    if pose:
        sp = io.start_pose
        print(f'\nrobot world pose (assuming it began at start_pose): x={pose[0]:.2f} y={pose[1]:.2f} '
              f'yaw={math.degrees(pose[2]):.0f} deg   start_pose = ({sp[0]:.2f}, {sp[1]:.2f}, {math.degrees(sp[2]):.0f} deg)')
    print('\nIf all lines are OK: base_test speeds, base_test turn, arm_tool stow, then stack.')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
