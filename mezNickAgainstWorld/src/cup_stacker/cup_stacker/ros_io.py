"""ROS 2 glue: one node that exposes odometry, lidar guard, camera detections, drive and arm."""
import math
import threading
import time

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from rosbot_msgs.msg import BlockDetection, JointControl

from .arm_kin import MAX_ANGLES, MIN_ANGLES
from .geometry import compose, inverse, to_world

IO_DEFAULTS = {
    'cmd_vel_topic': '/controller/cmd_vel',
    'odom_topic': '/odom',
    'scan_topic': '/scan',
    'detections_topic': '/cv4cups/cup_detections',
    'lidar_forward_deg': 0.0,       # direction of the robot's front in the lidar frame
    'guard_half_angle_deg': 30.0,
    'use_guard': True,
    # motion
    'min_turn_radius': 0.45,
    'yaw_gain': 1.0,
    'min_speed': 0.10,
    'max_speed': 0.20,
    'guard_distance': 0.20,
    # arm
    'open_grip': 100,
    'close_grip': 520,
    'stow_angles': [0.0, 35.0, -91.0, -64.0, 0.0],
    'hover': 0.07,
    'move_wait': 1.6,
    'grip_wait': 1.0,
    'pitches': [-45.0, -30.0, -60.0, -20.0, -70.0],
}


def declare_all(node, defaults):
    """Declare every default as a parameter (dynamic typing so 1 vs 1.0 in YAML never matters)."""
    out = {}
    for key, value in defaults.items():
        node.declare_parameter(key, value, ParameterDescriptor(dynamic_typing=True))
        got = node.get_parameter(key).value
        if isinstance(got, (list, tuple)) or hasattr(got, 'tolist'):
            got = [float(v) for v in list(got)]
        out[key] = got
    return out


class RobotIO(Node):
    def __init__(self, name='cup_stacker', defaults=None, start_pose=(0.0, 0.0, 0.0)):
        super().__init__(name)
        merged = dict(IO_DEFAULTS)
        merged.update(defaults or {})
        self.p = declare_all(self, merged)
        self.start_pose = tuple(self.p.get('start_pose', start_pose))
        self._odom = None             # latest odom pose (x, y, yaw)
        self._odom0 = None            # odom pose when the world frame was anchored
        self._odom_t = 0.0
        self._odom_n = 0
        self._scan = None
        self._scan_t = 0.0
        self._scan_n = 0
        self._dets = []               # (t, wx, wy, z)
        self._det_n = 0
        self.cmd_pub = self.create_publisher(Twist, self.p['cmd_vel_topic'], 10)
        self.arm_pub = self.create_publisher(JointControl, '/joint_control', 10)
        self.create_subscription(Odometry, self.p['odom_topic'], self._on_odom, qos_profile_sensor_data)
        self.create_subscription(LaserScan, self.p['scan_topic'], self._on_scan, qos_profile_sensor_data)
        self.create_subscription(BlockDetection, self.p['detections_topic'], self._on_det, 10)
        self._lock = threading.Lock()

    # ----- callbacks
    def _on_odom(self, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self._odom = (m.pose.pose.position.x, m.pose.pose.position.y, yaw)
        if self._odom0 is None:
            self._odom0 = self._odom
        self._odom_t = time.monotonic()
        self._odom_n += 1

    def _on_scan(self, m):
        self._scan = m
        self._scan_t = time.monotonic()
        self._scan_n += 1

    def _on_det(self, m):
        pose = self.world_pose()
        if pose is None:
            return
        wx, wy = to_world(pose, m.position.x, m.position.y)
        with self._lock:
            now = time.monotonic()
            self._dets.append((now, wx, wy, m.position.z))
            self._dets = [d for d in self._dets if now - d[0] < 4.0]
        self._det_n += 1

    # ----- world frame: the robot is assumed to be at start_pose when anchor() is called
    def anchor(self):
        """Declare 'the robot is at start_pose right now'."""
        if self._odom is None:
            return False
        self._odom0 = self._odom
        return True

    def odom_pose(self):
        return self._odom

    def odom_age(self):
        return time.monotonic() - self._odom_t if self._odom_t else float('inf')

    def world_pose(self):
        if self._odom is None:
            return None
        delta = compose(inverse(self._odom0), self._odom)
        return compose(self.start_pose, delta)

    # ----- vision
    def nearest(self, ref, radius, max_age):
        """Mean of the (up to 3) newest detections within `radius` of world point `ref`."""
        now = time.monotonic()
        with self._lock:
            hits = [d for d in self._dets if now - d[0] <= max_age
                    and math.hypot(d[1] - ref[0], d[2] - ref[1]) <= radius]
        if not hits:
            return None
        hits.sort(key=lambda d: -d[0])
        hits = hits[:3]
        n = len(hits)
        return (sum(h[1] for h in hits) / n, sum(h[2] for h in hits) / n, sum(h[3] for h in hits) / n)

    def samples(self, ref, radius, max_age, zmax=None):
        """All detections within `radius` of world point `ref` newer than max_age: [(x, y, z), ...]."""
        now = time.monotonic()
        with self._lock:
            return [(d[1], d[2], d[3]) for d in self._dets if now - d[0] <= max_age
                    and math.hypot(d[1] - ref[0], d[2] - ref[1]) <= radius
                    and (zmax is None or d[3] <= zmax)]

    # ----- lidar guard
    def front_range(self):
        if not self.p['use_guard'] or self._scan is None or time.monotonic() - self._scan_t > 1.0:
            return None
        m = self._scan
        centre = math.radians(self.p['lidar_forward_deg'])
        half = math.radians(self.p['guard_half_angle_deg'])
        best = None
        a = m.angle_min
        for r in m.ranges:
            if math.isfinite(r) and r > max(0.05, m.range_min):
                d = math.atan2(math.sin(a - centre), math.cos(a - centre))
                if abs(d) <= half and (best is None or r < best):
                    best = r
            a += m.angle_increment
        return best

    # ----- actuators
    def send_cmd(self, v, w):
        t = Twist()
        t.linear.x = float(v)
        t.angular.z = float(w)
        self.cmd_pub.publish(t)

    def send_arm(self, angles, grip):
        m = JointControl()
        clipped = [max(lo, min(hi, a)) for a, lo, hi in zip(angles, MIN_ANGLES, MAX_ANGLES)]
        m.rotation, m.joint1, m.joint2, m.joint3, m.wrist = [int(round(a)) for a in clipped]
        m.gripper = int(max(0, min(649, grip)))
        self.arm_pub.publish(m)


def spin_in_background(node):
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(node)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    return ex, th


def wait_for(cond, timeout, step=0.05):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(step)
    return cond()
