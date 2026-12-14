#!/usr/bin/env python3
"""Read-only JetRover/Nav2 command-path diagnostic.

Run with one supervised navigation goal active. Never sends motion commands.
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
        self.counts = {topic: 0 for topic in TOPICS}
        self.peaks = {topic: 0.0 for topic in TOPICS}
        self.nonzero = {topic: 0 for topic in TOPICS}
        self.subscriptions = []  # Keep subscriptions alive for the full sample.
        for topic in TOPICS:
            msg_type = Odometry if topic == '/odom' else Twist
            self.subscriptions.append(self.create_subscription(
                msg_type, topic,
                lambda msg, topic=topic: self.receive(topic, msg), 10))

    def receive(self, topic, msg):
        cmd = msg.twist.twist if topic == '/odom' else msg
        velocity = float(cmd.linear.x)
        self.latest[topic] = (velocity, float(cmd.angular.z))
        self.counts[topic] += 1
        self.peaks[topic] = max(self.peaks[topic], abs(velocity))
        if abs(velocity) > 0.025:
            self.nonzero[topic] += 1

    def report(self):
        print('\nREAD-ONLY ROS2 VELOCITY CHECK (5 seconds)')
        endpoints = {}
        for topic in TOPICS:
            pubs = self.get_publishers_info_by_topic(topic)
            subs = self.get_subscriptions_info_by_topic(topic)
            endpoints[topic] = (len(pubs), len(subs))
            names = ', '.join(sorted({p.node_name for p in pubs})) or '(none)'
            print(f'{topic}: pubs={len(pubs)} ({names}), subs={len(subs)}, '
                  f'samples={self.counts[topic]}, nonzero={self.nonzero[topic]}, '
                  f'peak |linear.x|={self.peaks[topic]:.3f} m/s, '
                  f'last={self.latest.get(topic)}')
        print('\nINTERPRETATION:')
        nav = self.nonzero['/cmd_vel_nav']
        cmd = self.nonzero['/cmd_vel']
        odom = self.nonzero['/odom']
        if not self.counts['/cmd_vel_nav']:
            print('No Nav2 command observed. Check whether controller_server is active, '
                  'the planner accepted a collision-free path, and navigation is not '
                  'waiting for a cup detection or recovery.')
        elif not nav:
            print('Nav2 emitted only zero linear velocity in the sample. Check logs for '
                  'planner failure, lethal-space start, rotation/recovery, and localization.')
        elif not self.counts['/cmd_vel'] or not cmd:
            print('Nav2 requested movement, but final /cmd_vel did not carry it. '
                  'Check velocity_smoother lifecycle, remappings and timeouts.')
        elif endpoints['/cmd_vel'][1] == 0:
            print('Final /cmd_vel has NO subscriber. Locate/launch the hardware base driver.')
        elif not self.counts['/odom'] or not odom:
            print('Nonzero /cmd_vel was observed, but /odom did not show translation. '
                  'Check base driver, motor enable/power, e-stop, hardware and odometry. '
                  'A ROS subscription alone cannot prove physical motor operation.')
        else:
            print('Nav2 commands and odometry both show movement. If the robot is visibly '
                  'stationary, inspect the odometry source for command-based dead reckoning.')
        print('This diagnostic does not certify safe localization, free space, or physical motion.')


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
