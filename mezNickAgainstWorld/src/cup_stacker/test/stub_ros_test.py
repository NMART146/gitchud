"""Import and run the ROS-facing code against stub rclpy modules (catches typos, wrong names)."""
import math, os, sys, types, threading, time
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

def mod(name, **attrs):
    m = types.ModuleType(name); m.__dict__.update(attrs); sys.modules[name] = m; return m

class Msg:
    def __init__(self, **kw): self.__dict__.update(kw)
class P(Msg): pass
class Param:
    def __init__(self, v): self.value = v
class Logger:
    def info(self, s, **k): print('[I]', s)
    def warn(self, s, **k): print('[W]', s)
    def error(self, s, **k): print('[E]', s)
class Pub:
    def __init__(self): self.sent = []
    def publish(self, m): self.sent.append(m)
class Node:
    def __init__(self, name): self._n = name; self._params = {}; self.subs = {}; self.pubs = {}
    def declare_parameter(self, k, v, d=None): self._params[k] = v
    def get_parameter(self, k): return Param(self._params[k])
    def create_publisher(self, t, topic, q): p = Pub(); self.pubs[topic] = p; return p
    def create_subscription(self, t, topic, cb, q): self.subs[topic] = cb
    def create_service(self, t, name, cb): self.subs[name] = cb
    def get_logger(self): return Logger()
    def get_name(self): return self._n
class Twist(Msg):
    def __init__(self): self.linear = Msg(x=0, y=0, z=0); self.angular = Msg(x=0, y=0, z=0)
class JC(Msg):
    def __init__(self): self.rotation = self.joint1 = self.joint2 = self.joint3 = self.wrist = self.gripper = 0
mod('rclpy'); mod('rclpy.node', Node=Node); mod('rclpy.qos', qos_profile_sensor_data=None)
mod('rclpy.executors', MultiThreadedExecutor=object); mod('rclpy.utilities')
mod('rcl_interfaces'); mod('rcl_interfaces.msg', ParameterDescriptor=lambda **k: None)
mod('geometry_msgs'); mod('geometry_msgs.msg', Twist=Twist)
mod('nav_msgs'); mod('nav_msgs.msg', Odometry=object)
mod('sensor_msgs'); mod('sensor_msgs.msg', LaserScan=object)
mod('std_msgs'); mod('std_msgs.msg', String=lambda data='': Msg(data=data))
mod('std_srvs'); mod('std_srvs.srv', Trigger=object)
mod('rosbot_msgs'); mod('rosbot_msgs.msg', BlockDetection=object, JointControl=JC)

from test.simbot import SimBot
from cup_stacker import stack_node
from cup_stacker.mission import DEFAULTS, Mission

node = stack_node.StackNode()
bot = SimBot(tuple(DEFAULTS['start_pose']))
# wire the sim into the node: odometry comes from the sim, commands go to the sim
def fake_odom():
    p = bot.pose()
    q = Msg(w=math.cos(p[2] / 2), z=math.sin(p[2] / 2), x=0.0, y=0.0)
    return Msg(pose=Msg(pose=Msg(position=Msg(x=p[0], y=p[1]), orientation=q)))
node._on_odom(fake_odom())
node.send_cmd = lambda v, w: bot.send(v, w)
node.motion.send = node.send_cmd
node.motion.sleep = lambda dt: (bot.sleep(dt), node._on_odom(fake_odom()))
node.motion.now = bot.now
node.arm.sleep = node.motion.sleep
node.mission.sleep = node.motion.sleep
node.mission.now = bot.now
node.mission.motion = node.motion
node.motion.get_front_range = lambda: None
# a camera that sees cups ahead
truth = [(-2.60, -2.30), (-2.80, -2.15), (-3.10, -1.80)]
from cup_stacker.geometry import to_robot
def det_loop_hook(dt):
    bot.sleep(dt); node._on_odom(fake_odom())
    for c in truth:
        fx, fy = to_robot(bot.pose(), *c)
        if 0.35 < math.hypot(fx, fy) < 2.5 and abs(math.atan2(fy, fx)) < 0.6:
            node._on_det(Msg(position=Msg(x=fx, y=fy, z=0.09)))
node.motion.sleep = det_loop_hook; node.arm.sleep = det_loop_hook; node.mission.sleep = det_loop_hook
node.mission.plan()
node._on_odom(fake_odom())
r = Msg(); node._on_start(None, r); print('start ->', r.success, r.message)
for _ in range(600):
    if not node.running: break
    time.sleep(0.1)
print('arm messages:', len(node.pubs['/joint_control'].sent))
sent = node.pubs['/joint_control'].sent[3]
print('sample arm msg:', sent.rotation, sent.joint1, sent.joint2, sent.joint3, sent.wrist, sent.gripper)
print('status messages:', [m.data for m in node.pubs['/cup_stacker/status'].sent][-1][:200])
assert not node.running
