"""Closed-loop Ackermann driving that needs nothing but odometry.

`Motion` is independent of ROS: it is given callables, so the same code runs on
the robot and in the offline simulator used by test/sim_test.py.

Steering convention: the controller is sent Twist(linear.x = v, angular.z = v * kappa)
where kappa is the path curvature (1/m, left positive). `yaw_gain` rescales kappa if
base_test shows the robot turning more or less than commanded.
"""
import math
import time

from .geometry import (pursuit_curvature, reachable_forward, to_robot, wrap)


class Motion:
    def __init__(self, get_pose, send, now=time.monotonic, sleep=time.sleep,
                 get_front_range=None, log=print, cfg=None):
        self.get_pose = get_pose            # () -> (x, y, yaw) in the world frame
        self.send = send                    # (v, w) -> None
        self.now = now
        self.sleep = sleep
        self.get_front_range = get_front_range   # () -> metres or None
        self.log = log
        c = dict(min_turn_radius=0.45, yaw_gain=1.0, min_speed=0.10, max_speed=0.20,
                 guard_distance=0.20, rate_hz=20.0, stuck_time=2.5, stuck_dist=0.02,
                 stop_check=None)
        c.update(cfg or {})
        self.c = c
        self.cancelled = False
        self.travelled = 0.0

    # -- low level ---------------------------------------------------------
    def stop(self, settle=0.3):
        for _ in range(4):
            self.send(0.0, 0.0)
            self.sleep(0.03)
        self.sleep(settle)

    def _cmd(self, v, kappa):
        kmax = 1.0 / self.c['min_turn_radius']
        kappa = max(-kmax, min(kmax, kappa))
        self.send(v, v * kappa * self.c['yaw_gain'])

    def _speed(self, wanted, dist_left, kappa):
        kmax = 1.0 / self.c['min_turn_radius']
        v = min(wanted, self.c['max_speed'])
        v = min(v, max(self.c['min_speed'], 0.9 * dist_left))     # slow near the goal
        v *= 1.0 - 0.2 * min(1.0, abs(kappa) / kmax)               # slow a little in tight turns
        return max(self.c['min_speed'], v)

    # -- drive to a point --------------------------------------------------
    def drive_to(self, target, tol=0.08, speed=0.15, guard=True, timeout=60.0,
                 stop_when=None, allow_reverse_out=True):
        """Drive forward to a world point. `target` is (x, y) or a callable returning one
        (so a moving estimate can be followed). Returns 'ok', 'stopped', 'stuck',
        'blocked', 'timeout' or 'cancelled'."""
        get_t = target if callable(target) else (lambda: target)
        t0 = self.now()
        period = 1.0 / self.c['rate_hz']
        win_t, win_pose, win_cmd = self.now(), self.get_pose(), 0.0
        reposition = 0
        kicked = False
        result = 'timeout'
        while True:
            if self.cancelled:
                result = 'cancelled'
                break
            pose = self.get_pose()
            gx, gy = get_t()
            tx, ty = to_robot(pose, gx, gy)
            d = math.hypot(tx, ty)
            if d <= tol:
                result = 'ok'
                break
            if stop_when is not None and stop_when():
                result = 'stopped'
                break
            if self.now() - t0 > timeout:
                result = 'timeout'
                break
            if guard and self.get_front_range is not None:
                fr = self.get_front_range()
                if fr is not None and fr < self.c['guard_distance']:
                    self.log(f'  drive_to: obstacle {fr:.2f} m ahead')
                    result = 'blocked'
                    break
            if not reachable_forward(tx, ty, self.c['min_turn_radius']) and d > 2 * tol:
                if allow_reverse_out and reposition < 3:
                    reposition += 1
                    self.log(f'  drive_to: goal ({tx:.2f},{ty:.2f}) is inside the turning circle; '
                             f'backing out on an arc (attempt {reposition})')
                    self.stop(0.1)
                    r = self._reverse_arc(get_t)
                    if r in ('stuck', 'cancelled'):
                        result = r
                        break
                    self.stop(0.2)
                    continue
            kappa = pursuit_curvature(tx, ty)
            if tx < 0:                                   # goal behind: turn hard toward its side
                kappa = math.copysign(1.0 / self.c['min_turn_radius'], ty if abs(ty) > 1e-3 else 1.0)
            v = self._speed(speed, d, kappa)
            if kicked:
                v = min(self.c['max_speed'] * 1.5, v * 1.5)
            self._cmd(v, kappa)
            # stuck detection: commanded motion but odometry does not change
            if self.now() - win_t >= self.c['stuck_time']:
                moved = math.hypot(pose[0] - win_pose[0], pose[1] - win_pose[1])
                if moved < self.c['stuck_dist']:
                    if not kicked:
                        self.log(f'  drive_to: only {moved * 100:.1f} cm in {self.c["stuck_time"]:.1f} s; '
                                 f'raising speed for a moment')
                        kicked = True
                    else:
                        self.log('  drive_to: STUCK - odometry does not move although v>0 is commanded')
                        result = 'stuck'
                        break
                else:
                    kicked = False
                win_t, win_pose = self.now(), pose
            self.sleep(period)
        self.stop()
        return result

    def _reverse_arc(self, get_t, max_len=0.9, speed=0.12):
        """Back up while swinging the nose toward the goal until it can be reached going forward."""
        kmax = 1.0 / self.c['min_turn_radius']
        period = 1.0 / self.c['rate_hz']
        start = self.get_pose()
        win_t, win_pose = self.now(), start
        t0 = self.now()
        result = 'ok'
        while True:
            if self.cancelled:
                result = 'cancelled'
                break
            pose = self.get_pose()
            gx, gy = get_t()
            tx, ty = to_robot(pose, gx, gy)
            if reachable_forward(tx, ty, self.c['min_turn_radius'] * 1.1) and tx > 0:
                break
            if math.hypot(pose[0] - start[0], pose[1] - start[1]) > max_len or self.now() - t0 > 12:
                break
            kappa = -math.copysign(kmax, ty if abs(ty) > 1e-3 else 1.0)    # nose swings toward the goal
            self._cmd(-max(self.c['min_speed'], speed), kappa)
            if self.now() - win_t >= self.c['stuck_time']:
                if math.hypot(pose[0] - win_pose[0], pose[1] - win_pose[1]) < self.c['stuck_dist']:
                    self.log('  reverse: STUCK - odometry does not move')
                    result = 'stuck'
                    break
                win_t, win_pose = self.now(), pose
            self.sleep(period)
        self.stop()
        return result

    def follow_line(self, a, b, lookahead=0.35, tol=0.06, speed=0.15, guard=True, timeout=60.0):
        """Drive onto the line a->b and along it to b, so the robot arrives pointing along it."""
        ux, uy = b[0] - a[0], b[1] - a[1]
        length = math.hypot(ux, uy)
        if length < 1e-6:
            return 'ok'
        ux, uy = ux / length, uy / length

        def carrot():
            p = self.get_pose()
            along = (p[0] - a[0]) * ux + (p[1] - a[1]) * uy
            along = max(0.0, min(length, along + lookahead))
            return a[0] + ux * along, a[1] + uy * along

        def done():
            p = self.get_pose()
            return math.hypot(p[0] - b[0], p[1] - b[1]) <= tol

        r = self.drive_to(carrot, tol=0.0, speed=speed, guard=guard, timeout=timeout, stop_when=done)
        return 'ok' if r == 'stopped' else r

    # -- straight line (forward or reverse), open loop on odometry ----------
    def drive_straight(self, dist, speed=0.12, guard=True, timeout=None):
        """Drive `dist` metres along the current heading (negative = reverse)."""
        direction = 1.0 if dist >= 0 else -1.0
        start = self.get_pose()
        yaw0 = start[2]
        timeout = timeout or (abs(dist) / max(0.05, speed) * 3 + 4.0)
        t0 = self.now()
        period = 1.0 / self.c['rate_hz']
        win_t, win_pose = self.now(), start
        result = 'ok'
        while True:
            if self.cancelled:
                result = 'cancelled'
                break
            pose = self.get_pose()
            done = (pose[0] - start[0]) * math.cos(yaw0) + (pose[1] - start[1]) * math.sin(yaw0)
            if direction * done >= abs(dist):
                break
            if self.now() - t0 > timeout:
                result = 'timeout'
                break
            if direction > 0 and guard and self.get_front_range is not None:
                fr = self.get_front_range()
                if fr is not None and fr < self.c['guard_distance']:
                    result = 'blocked'
                    break
            # hold the starting heading with a small curvature correction
            err = wrap(yaw0 - pose[2])
            kappa = max(-0.8, min(0.8, 1.5 * err))
            v = max(self.c['min_speed'], min(speed, self.c['max_speed']))
            self._cmd(direction * v, kappa * direction)
            if self.now() - win_t >= self.c['stuck_time']:
                if math.hypot(pose[0] - win_pose[0], pose[1] - win_pose[1]) < self.c['stuck_dist']:
                    self.log('  drive_straight: STUCK - odometry does not move')
                    result = 'stuck'
                    break
                win_t, win_pose = self.now(), pose
            self.sleep(period)
        self.stop()
        return result

    def follow_path(self, pts, lookahead=0.30, tol=0.07, speed=0.15, guard=True, timeout=60.0):
        """Track a sampled path [(x, y, yaw), ...] with pure pursuit. Returns like drive_to ('ok' on arrival)."""
        xy = [(p[0], p[1]) for p in pts]
        end = xy[-1]
        state = {'i': 0}

        def carrot():
            pose = self.get_pose()
            best, bd = state['i'], 1e9
            for j in range(state['i'], min(len(xy), state['i'] + 80)):
                d = math.hypot(xy[j][0] - pose[0], xy[j][1] - pose[1])
                if d < bd:
                    best, bd = j, d
            state['i'] = best
            acc, j = 0.0, best
            while j + 1 < len(xy) and acc < lookahead:
                acc += math.hypot(xy[j + 1][0] - xy[j][0], xy[j + 1][1] - xy[j][1])
                j += 1
            return xy[j]

        def done():
            p = self.get_pose()
            return math.hypot(p[0] - end[0], p[1] - end[1]) <= tol

        r = self.drive_to(carrot, tol=0.0, speed=speed, guard=guard, timeout=timeout,
                          stop_when=done, allow_reverse_out=False)
        return 'ok' if r == 'stopped' else r

    def drive_path(self, waypoints, tol=0.12, final_tol=0.08, **kw):
        """Visit several points in order. Stops at the first failure."""
        for i, wp in enumerate(waypoints):
            last = i == len(waypoints) - 1
            r = self.drive_to(wp, tol=final_tol if last else tol, **kw)
            if r != 'ok':
                return r
        return 'ok'
