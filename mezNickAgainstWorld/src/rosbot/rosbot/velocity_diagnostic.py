#!/usr/bin/env python3
"""Read-only ROS 2 velocity path diagnostic for JetRover.

Does not command any physical motion. Run while a supervised navigation goal is active.
"""
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

TOPICS = ('/cmd_vel_nav', '/cmd_vel', '/odom')

class Diagnostic(Node):
    def __init__(self):
        super().__init__('velocity_diagnostic')
        self.latest = {}
        self.counts = {t: 0 for t in TOPICS}
        for t in TOPICS:
            cls = Odometry if t == '/odom' else Twist
            self.create_subscription(cls, t, lambda msg, topic=t: self.receive(topic, msg), 10)

    def receive(self, topic, msg):
        twist = msg.twist.twist if topic == '/odom' else msg
        self.latest[topic] = (twist.linear.x, twist.angular.z)
        self.counts[topic] += 1

    def report(self):
        print('\nVelocity connections (read-only):')
        for t in TOPICS:
            pubs = self.get_publishers_info_by_topic(t)
            subs = self.get_subscriptions_info_by_topic(t)
            names = sorted(set(p.node_name for p in pubs))
            print(f'{t}: publishers={len(pubs)} {names}, subscribers={len(subs)}, samples={self.counts[t]}, last={self.latest.get(t)}')
        if not self.counts['/cmd_vel_nav']:
            print('No Nav2 velocity received during sample; check controller lifecycle/active goal.')
        if not self.counts['/cmd_vel']:
            print('No output received on /cmd_vel; check smoother lifecycle and remappings.')
        if self.counts['/cmd_vel'] and self.latest.get('/cmd_vel') == (0.0, 0.0):
            print('Final /cmd_vel currently ZERO; Nav2 may be stopped/recovering.')
        if self.latest.get('/cmd_vel') and self.latest.get('/odom'):
            cmd = self.latest['/cmd_vel'][0]
            odom = self.latest['/odom'][0]
            if abs(cmd) > 0.04 and abs(odom) < 0.005:
                print('WARNING: commanded nonzero translation, but /odom reports no movement. Check driver, e-stop, power and actual robot. No software-only diagnosis can prove motor operation.')
        print('Do NOT send movement goals unless physical localization and safety are verified.')

def main(args=None):
    rclpy.init(args=args)
    node = Diagnostic()
    try:
        end = time.monotonic() + 5.0
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.2)
        node.report()
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
