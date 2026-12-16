"""Arm sequences built on raw servo commands. ROS-free: `emit(angles, grip)` publishes."""
import time

from .arm_kin import IKError, solve


class Arm:
    def __init__(self, emit, sleep=time.sleep, log=print, cfg=None):
        self.emit = emit
        self.sleep = sleep
        self.log = log
        c = dict(open_grip=100, close_grip=520, move_wait=1.6, grip_wait=1.0,
                 stow_angles=[0.0, 35.0, -91.0, -64.0, 0.0], hover=0.07,
                 pitches=[-45.0, -30.0, -60.0, -20.0, -70.0])
        c.update(cfg or {})
        self.c = c
        self.grip = c['open_grip']

    def _go(self, angles, grip, wait=None):
        self.grip = int(grip)
        self.emit([float(a) for a in angles], int(grip))
        self.sleep(self.c['move_wait'] if wait is None else wait)

    def stow(self, grip=None):
        self._go(self.c['stow_angles'], self.grip if grip is None else grip)

    def open(self):
        self._go(self.c['stow_angles'], self.c['open_grip'], self.c['grip_wait'])

    def solve(self, x, y, z):
        return solve(x, y, z, pitches=tuple(self.c['pitches']))

    def check(self, x, y, z):
        """Return None when reachable, else an IKError whose .kind says which way to move the
        base: 'far' (drive forward a little), 'near' (back up a little) or 'limits'."""
        try:
            self.solve(x, y, z)
            return None
        except IKError as err:
            r = (x * x + y * y) ** 0.5
            if r > 1e-6:
                for kind, dr in (('far', -0.03), ('far', -0.06), ('near', 0.03), ('near', 0.06)):
                    k = (r + dr) / r
                    try:
                        self.solve(x * k, y * k, z)
                        err.kind = 'far' if dr < 0 else 'near'
                        return err
                    except IKError:
                        pass
            err.kind = 'limits'
            return err

    def pick(self, x, y, z):
        """Grab a cup at base-frame (x, y, z). Returns (ok, message)."""
        try:
            low, pitch = self.solve(x, y, z)
            high, _ = self.solve(x, y, z + self.c['hover'])
        except IKError as err:
            return False, f'pick unreachable ({err.kind}): {err}'
        self.log(f'  arm: pick at ({x:.3f},{y:.3f},{z:.3f}) pitch {pitch:.0f} -> '
                 f'{[round(a) for a in low]}')
        self._go(self.c['stow_angles'], self.c['open_grip'])          # unfold with open gripper
        self._go(high, self.c['open_grip'])                            # hover above the cup
        self._go(low, self.c['open_grip'])                             # lower around it
        self._go(low, self.c['close_grip'], self.c['grip_wait'])       # grab
        self._go(high, self.c['close_grip'])                           # lift
        self._go(self.c['stow_angles'], self.c['close_grip'])          # carry pose
        return True, 'pick done'

    def place(self, x, y, z):
        """Put the held cup down at base-frame (x, y, z). Returns (ok, message)."""
        try:
            low, pitch = self.solve(x, y, z)
            high, _ = self.solve(x, y, z + self.c['hover'])
        except IKError as err:
            return False, f'place unreachable ({err.kind}): {err}'
        self.log(f'  arm: place at ({x:.3f},{y:.3f},{z:.3f}) pitch {pitch:.0f} -> '
                 f'{[round(a) for a in low]}')
        self._go(high, self.c['close_grip'])                           # carry it over the spot
        self._go(low, self.c['close_grip'])                            # lower
        self._go(low, self.c['open_grip'], self.c['grip_wait'])        # release
        self._go(high, self.c['open_grip'])                            # back away upward
        self._go(self.c['stow_angles'], self.c['open_grip'])           # fold
        return True, 'place done'
