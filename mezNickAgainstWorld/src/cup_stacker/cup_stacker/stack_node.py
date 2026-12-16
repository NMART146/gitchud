"""Entry point: wait for a start command, then run the three-cup mission.

  ros2 run cup_stacker stack --ros-args --params-file <share>/config/stack.yaml
  ros2 service call /cup_stacker/start std_srvs/srv/Trigger     # begin (robot must be at start_pose)
  ros2 service call /cup_stacker/cancel std_srvs/srv/Trigger    # stop everything
Options after the node name:  --plan  print the geometry and exit,  --auto  start after 5 s.
"""
import sys
import threading
import time

import rclpy
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .arm import Arm
from .mission import DEFAULTS, Mission
from .motion import Motion
from .ros_io import IO_DEFAULTS, RobotIO, spin_in_background, wait_for


class StackNode(RobotIO):
    def __init__(self):
        defaults = dict(DEFAULTS)
        super().__init__('cup_stacker', defaults)
        self.status_pub = self.create_publisher(String, '/cup_stacker/status', 10)
        self.say = lambda text: (self.get_logger().info(text), self.status_pub.publish(String(data=text)))
        self.motion = Motion(self.world_pose_or_start, self.send_cmd, get_front_range=self.front_range,
                             log=lambda s: self.get_logger().info(s), cfg={
                                 k: self.p[k] for k in ('min_turn_radius', 'yaw_gain', 'min_speed',
                                                        'max_speed', 'guard_distance')})
        self.arm = Arm(self.send_arm, log=lambda s: self.get_logger().info(s), cfg={
            k: self.p[k] for k in ('open_grip', 'close_grip', 'stow_angles', 'hover', 'move_wait',
                                   'grip_wait', 'pitches')})
        mission_cfg = {k: self.p[k] for k in DEFAULTS}
        self.mission = Mission(mission_cfg, self.motion, self.arm, self.world_pose_or_start, self,
                               log=lambda s: self.get_logger().info(s),
                               stage_cb=lambda cup, stage, text: self.say(f'cup {cup} [{stage}] {text}'))
        self.running = False
        self.create_service(Trigger, '~/start', self._on_start)
        self.create_service(Trigger, '~/cancel', self._on_cancel)

    def world_pose_or_start(self):
        pose = self.world_pose()
        return pose if pose is not None else self.start_pose

    def _on_start(self, req, res):
        if self.running:
            res.success, res.message = False, 'already running'
            return res
        if self._odom is None:
            res.success, res.message = False, f'no odometry on {self.p["odom_topic"]}; run preflight'
            return res
        self.running = True
        threading.Thread(target=self._run, daemon=True).start()
        res.success, res.message = True, 'started'
        return res

    def _on_cancel(self, req, res):
        self.mission.cancelled = True
        self.motion.cancelled = True
        for _ in range(5):
            self.send_cmd(0.0, 0.0)
        res.success, res.message = True, 'cancelling'
        return res

    def _run(self):
        try:
            self.anchor()
            self.mission.cancelled = False
            self.motion.cancelled = False
            self.say(f'START. Assuming the robot is at start pose {self.start_pose}.')
            results = self.mission.run()
            self.say('FINISHED: ' + Mission.summary(results))
        except Exception as err:
            self.get_logger().error(f'mission crashed: {type(err).__name__}: {err}')
        finally:
            for _ in range(5):
                self.send_cmd(0.0, 0.0)
            self.running = False


def main(argv=None):
    args = [a for a in (argv if argv is not None else sys.argv[1:])]
    rclpy.init(args=None)
    ros_args = rclpy.utilities.remove_ros_args(sys.argv)
    flags = set(ros_args[1:])
    node = StackNode()
    ex, th = spin_in_background(node)
    node.mission.plan()
    if '--plan' in flags:
        rclpy.shutdown()
        return
    node.say('Ready. Waiting for: ros2 service call /cup_stacker/start std_srvs/srv/Trigger')
    if '--auto' in flags:
        time.sleep(5.0)
        node._on_start(None, type('R', (), {})())
    try:
        while rclpy.ok():
            time.sleep(0.2)
    except KeyboardInterrupt:
        pass
    finally:
        node.mission.cancelled = True
        node.motion.cancelled = True
        for _ in range(5):
            node.send_cmd(0.0, 0.0)
            time.sleep(0.02)
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
