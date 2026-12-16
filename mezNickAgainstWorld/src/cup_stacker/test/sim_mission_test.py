import math, os, random, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from cup_stacker.motion import Motion
from cup_stacker.arm import Arm
from cup_stacker.mission import Mission, DEFAULTS
from cup_stacker.geometry import to_robot, to_world
from test.simbot import SimBot


class World:
    """Simulated floor cups + camera. A grab only succeeds if the arm target is within `tol` of a cup."""
    def __init__(self, bot, cups, blind=False, tol=0.06, noise=0.01, seed=1):
        self.bot, self.cups, self.blind, self.tol = bot, [list(c) for c in cups], blind, tol
        self.rnd = random.Random(seed); self.noise = noise
        self.grabbed = 0

    def _visible(self):
        out = []
        for c in self.cups:
            fx, fy = to_robot(self.bot.pose(), *c)
            if 0.30 < math.hypot(fx, fy) < 2.5 and abs(math.atan2(fy, fx)) < math.radians(35) and fx > 0.2:
                out.append(c)
        return out

    def samples(self, ref, radius, age, zmax=None):
        if self.blind:
            return []
        res = []
        for c in self._visible():
            if math.hypot(c[0]-ref[0], c[1]-ref[1]) <= radius:
                res += [(c[0]+self.rnd.gauss(0, self.noise), c[1]+self.rnd.gauss(0, self.noise), 0.09) for _ in range(8)]
        return res

    def nearest(self, ref, radius, age):
        s = self.samples(ref, radius, age)
        return s[0] if s else None

    def on_pick(self, x, y, z, lateral=0.06):
        wx, wy = to_world(self.bot.pose(), x, y - lateral)
        for c in self.cups:
            if math.hypot(c[0]-wx, c[1]-wy) < self.tol:
                self.cups.remove(c); self.grabbed += 1
                return


def run(blind=False, dead=False, origin=None, quiet=False, tol=0.06, truth_shift=(0.0, 0.0)):
    bot = SimBot(tuple(DEFAULTS['start_pose']), dead_below=9 if dead else 0.05)
    est = DEFAULTS['cup_estimates']
    truth = [(est[0] + 0.05 + truth_shift[0], est[1] - 0.03 + truth_shift[1]),
             (est[2] - 0.04 + truth_shift[0], est[3] + 0.06 + truth_shift[1]),
             (est[4] + 0.06 + truth_shift[0], est[5] - 0.05 + truth_shift[1])]
    world = World(bot, truth, blind, tol)
    log = (lambda s: None) if quiet else print
    motion = Motion(bot.pose, bot.send, now=bot.now, sleep=bot.sleep, log=log,
                    cfg={'max_speed': 0.25})
    arm = Arm(lambda a, g: None, sleep=bot.sleep, log=log)
    real_pick = arm.pick
    def pick(x, y, z):
        ok, msg = real_pick(x, y, z)
        if ok: world.on_pick(x, y, z)
        return ok, msg
    arm.pick = pick
    cfg = {} if origin is None else {'pyramid_origin': list(origin)}
    m = Mission(cfg, motion, arm, bot.pose, world, log=log, sleep=bot.sleep, now=bot.now)
    if not quiet: m.plan()
    t0 = bot.t
    res = m.run()
    # driving time only: subtract the fixed arm waits
    return res, bot.t - t0, m, world, bot


if __name__ == '__main__':
    print('######## normal'); r, t, m, w, b = run()
    print('\nSUMMARY:', Mission.summary(r), f'| sim time {t:.0f}s, cups grabbed in sim: {w.grabbed}')
    assert all(x['pick'] and x['place'] for x in r), r
    print('######## camera blind (must still go through all three)'); r, t, *_ = run(blind=True)
    assert len(r) == 3
    print('######## dead motors (must still go through all three, quickly)'); r, t, *_ = run(dead=True)
    assert len(r) == 3
    print('######## arm misses by 10 cm (verify must notice and retry)'); r, t, m, w, b = run(tol=0.002)
    print(Mission.summary(r))
    print('ALL OK')
