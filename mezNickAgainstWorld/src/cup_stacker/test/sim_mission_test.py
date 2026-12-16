import math, os, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from cup_stacker.motion import Motion
from cup_stacker.arm import Arm
from cup_stacker.mission import Mission, DEFAULTS
from cup_stacker.geometry import to_robot
from test.simbot import SimBot

class FakeVision:
    def __init__(self, bot, cups, blind=False):
        self.bot, self.cups, self.blind = bot, cups, blind
    def nearest(self, ref, radius, age):
        if self.blind: return None
        best = None
        for c in self.cups:
            fx, fy = to_robot(self.bot.pose(), *c)
            if 0.35 < math.hypot(fx, fy) < 2.5 and abs(math.atan2(fy, fx)) < math.radians(35) and fx > 0.2:
                d = math.hypot(c[0]-ref[0], c[1]-ref[1])
                if d <= radius and (best is None or d < best[0]):
                    best = (d, (c[0], c[1], 0.09))
        return best[1] if best else None

def run(blind=False, dead=False):
    bot = SimBot(tuple(DEFAULTS['start_pose']), dead_below=9 if dead else 0.05)
    truth = [(-2.60, -2.30), (-2.80, -2.15), (-3.10, -1.80)]    # estimates are a few cm off
    vis = FakeVision(bot, truth, blind)
    log = lambda s: print(s)
    motion = Motion(bot.pose, bot.send, now=bot.now, sleep=bot.sleep, log=log)
    arm_calls = []
    arm = Arm(lambda a, g: arm_calls.append((a, g)), sleep=bot.sleep, log=log)
    m = Mission({}, motion, arm, bot.pose, vis, log=log, sleep=bot.sleep, now=bot.now)
    m.plan()
    res = m.run()
    print('\nSUMMARY:', Mission.summary(res))
    print(f'sim time {bot.t:.0f}s, final pose {tuple(round(v,2) for v in bot.pose())}, arm commands {len(arm_calls)}')
    return res

print('######## normal'); r = run()
assert all(x['pick'] and x['place'] for x in r), r
print('######## camera blind (must still go through all three)'); r = run(blind=True)
assert len(r) == 3
print('######## dead motors (must still go through all three, quickly)'); r = run(dead=True)
assert len(r) == 3
print('ALL OK')
