"""Bench tests for the driving hardware. They move the robot a little - read the prompts.

  ros2 run cup_stacker base_test probe        no motion: topics, rates, who listens to /cmd_vel
  ros2 run cup_stacker base_test speeds       find the slowest speed that really moves the robot
  ros2 run cup_stacker base_test turn         measure steering direction and gain
  ros2 run cup_stacker base_test drive 0.3    drive 0.3 m forward (negative = reverse)
Keep a hand on the power switch. Each test asks for 'yes' first.
"""
import math
import sys
import time

import rclpy

from .ros_io import RobotIO, spin_in_background, wait_for


def confirm(text):
    print('\n' + text)
    return input("type 'yes' to go: ").strip().lower() == 'yes'


class Bench:
    def __init__(self, io):
        self.io = io

    def hold(self, v, w, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.io.send_cmd(v, w)
            time.sleep(0.05)

    def halt(self):
        for _ in range(6):
            self.io.send_cmd(0.0, 0.0)
            time.sleep(0.05)
        time.sleep(0.5)

    def pose(self):
        return self.io.odom_pose()


def probe(io):
    topic = io.p['cmd_vel_topic']
    time.sleep(3.0)
    print(f'\n--- {topic} ---')
    for kind, infos in (('subscribers (who obeys it)', io.get_subscriptions_info_by_topic(topic)),
                        ('publishers (who else commands the base)', io.get_publishers_info_by_topic(topic))):
        print(f'{kind}:')
        for i in infos:
            if i.node_name != io.get_name():
                print(f'   {i.node_namespace.rstrip("/")}/{i.node_name}')
    print('\nIf anything such as velocity_smoother, controller_server, teleop or joy publishes here, stop it,'
          '\nor it will fight this program for the motors.')
    print(f'\nodom : {io._odom_n} msgs in 3 s, last pose {io.odom_pose()}')
    print(f'scan : {io._scan_n} msgs in 3 s, front range {io.front_range()}')
    print(f'cups : {io._det_n} detections in 3 s')
    print('\nBase topics that exist:')
    for name, types in sorted(io.get_topic_names_and_types()):
        if any(k in name for k in ('cmd_vel', 'odom', 'scan', 'joint', 'cup', 'depth_cam/color/image')):
            print(f'   {name}  {types[0] if types else ""}')


def speeds(io):
    b = Bench(io)
    if io.odom_pose() is None:
        print('no /odom - cannot test'); return
    if not confirm('Robot will creep forward ~1 s then reverse ~1 s at 6 speeds (max 0.20 m/s, <0.25 m each way).\n'
                   'Clear about 0.5 m ahead AND behind.'):
        return
    print(f'\n{"cmd m/s":>8} {"moved fwd (cm)":>15} {"moved back (cm)":>16}   verdict')
    first_good = None
    for v in (0.05, 0.08, 0.10, 0.12, 0.15, 0.20):
        res = []
        for sign in (1, -1):
            p0 = b.pose()
            b.hold(sign * v, 0.0, 1.0)
            b.halt()
            p1 = b.pose()
            res.append(math.hypot(p1[0] - p0[0], p1[1] - p0[1]) * 100)
        ok = min(res) > 0.5 * v * 100 * 0.7
        if ok and first_good is None:
            first_good = v
        print(f'{v:8.2f} {res[0]:15.1f} {res[1]:16.1f}   {"moves" if ok else "NOT MOVING (below stiction or no response)"}')
    if first_good is None:
        print('\nThe wheels never moved according to /odom. Either the base ignores this topic '
              f'({io.p["cmd_vel_topic"]}), something else is overriding it, or /odom is not from the wheels.\n'
              'Run `probe`, and check by eye whether the wheels spin.')
    else:
        print(f'\nSet  min_speed: {max(first_good, 0.08):.2f}  in stack.yaml (and keep drive_speed above it).')


def turn(io):
    b = Bench(io)
    if io.odom_pose() is None:
        print('no /odom - cannot test'); return
    if not confirm('Robot will drive a small arc to the LEFT (1.5 s, ~0.2 m), then back it out, then the same to the RIGHT.\n'
                   'Clear about 0.6 m around the robot.'):
        return
    v, w = 0.12, 0.25
    out = {}
    for name, sign in (('left', 1), ('right', -1)):
        p0 = b.pose()
        b.hold(v, sign * w, 1.5)
        b.halt()
        p1 = b.pose()
        dyaw = math.atan2(math.sin(p1[2] - p0[2]), math.cos(p1[2] - p0[2]))
        expected = sign * w * 1.5
        out[name] = (dyaw, expected)
        b.hold(-v, sign * w, 1.5)      # same steering, reversed: returns roughly to the start
        b.halt()
        print(f'{name:5s}: commanded yaw change {math.degrees(expected):+6.1f} deg, odometry says {math.degrees(dyaw):+6.1f} deg')
    gains = [d / e for d, e in out.values() if abs(e) > 1e-6]
    c = sum(gains) / len(gains)
    print(f'\nmeasured steering response c = {c:+.2f}   (1.00 = exactly as commanded)')
    if c < -0.3:
        print('Steering is INVERTED. Set  yaw_gain: -1.0  in stack.yaml.')
    elif abs(c) < 0.2:
        print('Almost no turning. The robot may be limited in steering angle or ignoring angular.z; '
              'try  yaw_gain: 3.0  and rerun this test, or tell me the numbers.')
    else:
        print(f'Set  yaw_gain: {1.0 / c:.2f}  in stack.yaml (then rerun to confirm c ~ 1.00).')


def drive(io, dist):
    b = Bench(io)
    if not confirm(f'Robot will drive {dist:+.2f} m straight at 0.12 m/s.'):
        return
    p0 = b.pose()
    sign = 1 if dist >= 0 else -1
    end = time.monotonic() + abs(dist) / 0.12 + 6
    while time.monotonic() < end:
        p = b.pose()
        if math.hypot(p[0] - p0[0], p[1] - p0[1]) >= abs(dist):
            break
        io.send_cmd(sign * 0.12, 0.0)
        time.sleep(0.05)
    b.halt()
    p1 = b.pose()
    print(f'odometry moved {math.hypot(p1[0] - p0[0], p1[1] - p0[1]):.3f} m - compare with a tape measure.')


def main():
    rclpy.init()
    cmd = (sys.argv[1] if len(sys.argv) > 1 else 'probe')
    io = RobotIO('base_test')
    spin_in_background(io)
    try:
        wait_for(lambda: io.odom_pose() is not None, 3.0)
        if cmd == 'probe':
            probe(io)
        elif cmd == 'speeds':
            speeds(io)
        elif cmd == 'turn':
            turn(io)
        elif cmd == 'drive':
            drive(io, float(sys.argv[2]) if len(sys.argv) > 2 else 0.3)
        else:
            print(__doc__)
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(6):
            io.send_cmd(0.0, 0.0)
            time.sleep(0.03)
        rclpy.shutdown()


if __name__ == '__main__':
    main()
