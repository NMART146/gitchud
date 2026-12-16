"""Arm inverse kinematics (same geometry as the factory ik_node, no ROS imports).

Base frame: x forward, y left, z up (metres). Angles are servo degrees
[rotation, joint1, joint2, joint3, wrist], zero shoulder = arm upright.
"""
import math
import numpy as np

L0 = 0.05 + 0.0654868 + 0.0338648 + 0.0772047   # shoulder height above the floor
L1 = 0.130
L2 = 0.130
L3 = 0.055
TOOL = 0.117
MIN_ANGLES = np.array([-120, -90, -120, -120, -120], dtype=float)
MAX_ANGLES = np.array([120, 66, 120, 120, 120], dtype=float)


class IKError(ValueError):
    """kind is one of: 'far' (too far away), 'near' (too close), 'limits', 'bad'."""

    def __init__(self, kind, text):
        super().__init__(text)
        self.kind = kind


def inverse_kinematics(x, y, z, roll=0.0, pitch=-45.0):
    if not np.all(np.isfinite([x, y, z, roll, pitch])):
        raise IKError('bad', 'non-finite target')
    radius = math.hypot(x, y)
    if radius < 1e-6:
        raise IKError('near', 'target is on the base axis')
    rotation = math.degrees(math.atan2(y, x))
    p = math.radians(pitch)
    wz = z - L0 - (L3 + TOOL) * math.sin(p)
    wr = radius - (L3 + TOOL) * math.cos(p)
    dist = math.hypot(wr, wz)
    if dist > L1 + L2 + 1e-9:
        raise IKError('far', f'wrist centre {dist:.3f} m away, reach is {L1 + L2:.3f}')
    if dist < abs(L1 - L2) + 1e-9:
        raise IKError('near', 'wrist centre too close to the shoulder')
    elbow = math.acos(max(-1.0, min(1.0, (dist ** 2 - L1 ** 2 - L2 ** 2) / (2 * L1 * L2))))
    for t2 in (elbow, -elbow):
        t1 = math.atan2(wz, wr) - math.atan2(L2 * math.sin(t2), L1 + L2 * math.cos(t2))
        t3 = pitch - math.degrees(t1 + t2)
        ang = np.array([rotation, math.degrees(t1) - 90.0, math.degrees(t2), t3, roll])
        ang = (ang + 180.0) % 360.0 - 180.0
        if np.all(ang >= MIN_ANGLES - 1e-9) and np.all(ang <= MAX_ANGLES + 1e-9):
            return [float(v) for v in ang]
    # Radial distance to the target decides whether to step forward or back.
    kind = 'far' if radius > 0.22 else 'near'
    raise IKError(kind, f'no elbow bend fits the servo limits at r={radius:.3f} z={z:.3f} pitch={pitch:.0f}')


def solve(x, y, z, pitches=(-45.0, -30.0, -60.0, -20.0, -70.0, -10.0, -80.0), roll=0.0):
    """Try several gripper pitches; return (angles, pitch_used). Raises the last IKError."""
    last = None
    for pitch in pitches:
        try:
            return inverse_kinematics(x, y, z, roll, pitch), pitch
        except IKError as err:
            last = err
    raise last
