"""Move the arm by hand to find good poses. No navigation involved.

  ros2 run cup_stacker arm_tool stow                    go to the stow pose from stack.yaml
  ros2 run cup_stacker arm_tool raw 0 35 -91 -64 0 100  rotation j1 j2 j3 wrist gripper (servo degrees, pulse)
  ros2 run cup_stacker arm_tool xyz 0.27 0.0 0.03       IK to a base-frame point (x forward, y left, z up)
  ros2 run cup_stacker arm_tool open | close            gripper only (keeps the last angles)
  ros2 run cup_stacker arm_tool table                   which pick/place points are reachable (no motion)
"""
import sys
import time

import rclpy

from .arm import Arm
from .arm_kin import IKError, solve
from .ros_io import IO_DEFAULTS, RobotIO, spin_in_background


def main():
    rclpy.init()
    args = sys.argv[1:]
    if not args:
        print(__doc__)
        rclpy.shutdown()
        return
    io = RobotIO('arm_tool')
    spin_in_background(io)
    time.sleep(0.7)
    arm = Arm(io.send_arm, cfg={k: io.p[k] for k in ('open_grip', 'close_grip', 'stow_angles', 'hover',
                                                      'move_wait', 'grip_wait', 'pitches')})
    cmd = args[0]
    try:
        if cmd == 'stow':
            arm.stow(arm.c['open_grip'])
        elif cmd == 'raw' and len(args) == 7:
            v = [float(a) for a in args[1:]]
            arm._go(v[:5], v[5])
            print('sent', v)
        elif cmd == 'xyz' and len(args) >= 4:
            x, y, z = (float(a) for a in args[1:4])
            angles, pitch = solve(x, y, z)
            print(f'pitch {pitch:.0f} -> servo angles {[round(a, 1) for a in angles]}')
            arm._go(angles, arm.c['open_grip'])
        elif cmd in ('open', 'close'):
            arm._go(arm.c['stow_angles'], arm.c['open_grip'] if cmd == 'open' else arm.c['close_grip'], 1.0)
        elif cmd == 'table':
            print('x\\y   ' + ''.join(f'{y:7.2f}' for y in (-0.10, -0.05, 0.0, 0.05, 0.10)))
            for z in (0.02, 0.05, 0.13):
                print(f'z={z:.2f}')
                for x in (0.20, 0.24, 0.27, 0.30, 0.33, 0.36):
                    row = ''
                    for y in (-0.10, -0.05, 0.0, 0.05, 0.10):
                        try:
                            solve(x, y, z)
                            row += '     ok'
                        except IKError:
                            row += '      .'
                    print(f'  {x:.2f}{row}')
        else:
            print(__doc__)
    finally:
        time.sleep(0.2)
        rclpy.shutdown()


if __name__ == '__main__':
    main()
