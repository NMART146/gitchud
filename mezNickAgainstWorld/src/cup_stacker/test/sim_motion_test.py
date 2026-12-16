import math, os, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from cup_stacker.motion import Motion
from test.simbot import SimBot


def make(pose, **kw):
    b = SimBot(pose, **kw)
    m = Motion(b.pose, b.send, now=b.now, sleep=b.sleep, log=lambda s: print(s),
               cfg={'min_turn_radius': 0.45})
    return b, m

cases = {
  'ahead 1.5m':        ((0, 0, 0), (1.5, 0.0)),
  'left-forward':      ((0, 0, 0), (1.0, 0.8)),
  'right-forward':     ((0, 0, 0), (1.0, -0.8)),
  'hard left near':    ((0, 0, 0), (0.3, 0.5)),     # inside turning circle
  'behind':            ((0, 0, 0), (-0.6, 0.3)),
  'start->cup1 area':  ((-3.69, -2.65, 0.64), (-2.4, -2.0)),
}
bad = 0
for name, (pose, tgt) in cases.items():
    b, m = make(pose)
    r = m.drive_to(tgt, tol=0.10, speed=0.15, timeout=90)
    err = math.hypot(b.x - tgt[0], b.y - tgt[1])
    ok = r == 'ok' and err < 0.12
    bad += not ok
    print(f'{name:20s} -> {r:8s} err={err:.3f} t={b.t:5.1f}s {"PASS" if ok else "FAIL"}\n')

b, m = make((0, 0, 0.3))
r = m.drive_straight(-0.4)
d = math.hypot(b.x, b.y)
print('reverse 0.4:', r, f'moved {d:.3f}  yaw drift {b.yaw-0.3:+.3f}', 'PASS' if abs(d-0.4) < 0.05 and abs(b.yaw-0.3) < 0.05 else 'FAIL')
bad += not (abs(d-0.4) < 0.05)

# dead motors -> must report stuck rather than loop forever
b = SimBot((0, 0, 0), dead_below=9.0)
m = Motion(b.pose, b.send, now=b.now, sleep=b.sleep, log=print)
r = m.drive_to((1, 0), timeout=30)
print('dead motors ->', r, 'PASS' if r == 'stuck' else 'FAIL')
bad += r != 'stuck'
sys.exit(1 if bad else 0)
