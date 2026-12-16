"""Three-cup pyramid mission. ROS-free; talks to the robot through Motion / Arm / Vision objects."""
import math
import time

from . import dubins
from .geometry import detour, reachable_forward, to_robot, to_world, unit, wrap

DEFAULTS = {
    # --- where things are (world frame = the map frame of your pyramid.yaml) ---
    'start_pose': [-3.6886, -2.6476, 0.6399],            # x, y, yaw(rad) the robot is placed at
    'cup_estimates': [-2.64, -2.33, -2.85, -2.08, -3.14, -1.77],   # cup1 x,y, cup2 x,y, cup3 x,y
    'pick_order': [1, 2, 3],
    # Pyramid: origin = centre of the two bottom cups. axis_deg < -900 means "pointing away from the cups".
    'pyramid_origin': [-2.31, -2.70],
    'pyramid_axis_deg': -999.0,
    'slot_offsets': [0.0, 0.06, 0.0, -0.06, 0.0, 0.0],   # per cup [u(forward), v(left)] in the pyramid frame
    'slot_heights': [0.05, 0.05, 0.13],                   # arm target z for cup 1, 2, 3 (m above floor)
    'keepout_radius': 0.0,                                # >0: detour around the stack when fetching cups
    # --- driving ---
    'drive_speed': 0.22,
    'plan_radius': 0.50,                                  # turning radius used for path planning (a bit above the minimum)
    'pick_fix_range': 0.45,                               # stop here (camera still sees the cup) and measure it
    'pick_range': 0.29,                                   # base-to-cup distance used for the grab
    'place_range': 0.29,                                  # base-to-slot distance used for the place
    'place_max_bearing_deg': 60.0,                        # place without driving only if the slot is this far ahead
    'retreat_distance': 0.20,                             # reverse after each place
    'cup_match_radius': 0.50,                             # accept a first detection this close to the estimate
    'detection_max_age': 1.5,
    'look_time': 1.5,
    # --- arm target tuning (same meaning as the old sequencer) ---
    'pick_lateral_offset': 0.06,
    'pick_vertical_offset': -0.0858,
    'pick_z_default': 0.02,
    'verify_pick': True,                                  # after lifting, look at the floor: cup still there = failed grab
    # --- behaviour ---
    'pick_attempts': 2,
    'place_after_failed_pick': True,
    'continue_on_failure': True,
}


def _median(v):
    v = sorted(v)
    n = len(v)
    return v[n // 2] if n % 2 else 0.5 * (v[n // 2 - 1] + v[n // 2])


class Mission:
    def __init__(self, cfg, motion, arm, get_pose, vision, log=print, sleep=time.sleep,
                 now=time.monotonic, stage_cb=None):
        self.c = dict(DEFAULTS)
        self.c.update(cfg or {})
        self.motion, self.arm, self.vision = motion, arm, vision
        self.get_pose, self.log, self.sleep, self.now = get_pose, log, sleep, now
        self.stage_cb = stage_cb or (lambda cup, stage, text: None)
        self.cancelled = False
        e = self.c['cup_estimates']
        self.cups = [(e[0], e[1]), (e[2], e[3]), (e[4], e[5])]
        o = self.c['pyramid_origin']
        self.origin = (o[0], o[1])
        self.cup_pos = list(self.cups)          # refined during the run
        ax = self.c['pyramid_axis_deg']
        if ax < -900:
            cx = sum(c[0] for c in self.cups) / 3.0
            cy = sum(c[1] for c in self.cups) / 3.0
            self.u = unit(self.origin[0] - cx, self.origin[1] - cy)
        else:
            self.u = (math.cos(math.radians(ax)), math.sin(math.radians(ax)))
        self.n = (-self.u[1], self.u[0])
        so = self.c['slot_offsets']
        self.slots = []
        for k in range(3):
            du, dv = so[2 * k], so[2 * k + 1]
            self.slots.append((self.origin[0] + self.u[0] * du + self.n[0] * dv,
                               self.origin[1] + self.u[1] * du + self.n[1] * dv))

    # ------------------------------------------------------------------ plan
    def plan(self):
        """Print the geometry and check arm reachability. Moves nothing."""
        self.log('--- PLAN (nothing moves) ---')
        sp = self.c['start_pose']
        self.log(f'start pose       : x={sp[0]:.2f} y={sp[1]:.2f} yaw={math.degrees(sp[2]):.0f} deg')
        for i, c in enumerate(self.cups, 1):
            self.log(f'cup {i} estimate   : ({c[0]:.2f}, {c[1]:.2f})  {math.hypot(c[0]-sp[0], c[1]-sp[1]):.2f} m from start')
        self.log(f'pyramid origin   : ({self.origin[0]:.2f}, {self.origin[1]:.2f}), '
                 f'axis {math.degrees(math.atan2(self.u[1], self.u[0])):.0f} deg')
        rng = self.c['place_range']
        for k in range(3):
            z = self.c['slot_heights'][k]
            err = self.arm.check(rng, 0.0, z)
            self.log(f'place slot {k + 1}     : world ({self.slots[k][0]:.2f}, {self.slots[k][1]:.2f}) z={z:.2f}; '
                     f'at {rng:.2f} m ahead the arm {"reaches it" if err is None else "CANNOT reach it: " + str(err)}')
        for x in (0.24, 0.27, 0.30, 0.33):
            err = self.arm.check(x, 0.0, self.c['pick_z_default'])
            self.log(f'pick at x={x:.2f}    : {"reachable" if err is None else "NOT reachable: " + str(err)}')
        self.log('----------------------------')

    # --------------------------------------------------------------- helpers
    def _dist(self, p):
        pose = self.get_pose()
        return math.hypot(p[0] - pose[0], p[1] - pose[1])

    def _plan_to(self, target, stop_range, offsets=(0.0,)):
        """Shortest forward-only path (Dubins, minimum radius plan_radius) from the robot to a point
        `stop_range` from `target`, ending pointing at it (or turned by one of `offsets` degrees, which the
        arm's rotation joint absorbs). Tries 24 arrival directions. Returns the points or None."""
        pose = self.get_pose()
        rho = float(self.c['plan_radius'])
        at_stack = math.hypot(target[0] - self.origin[0], target[1] - self.origin[1]) < 0.40
        best, best_cost = None, 1e9
        for k in range(24):
            th = 2 * math.pi * k / 24
            ux, uy = math.cos(th), math.sin(th)
            for off in offsets:
                goal = (target[0] + stop_range * ux, target[1] + stop_range * uy,
                        wrap(math.atan2(-uy, -ux) + math.radians(off)))
                res = dubins.path(pose, goal, rho, step=0.05)
                if res is None:
                    continue
                length, pts = res
                cost = length + 0.004 * abs(off)
                if not at_stack and self.c['keepout_radius'] > 0:
                    near = min(math.hypot(p[0] - self.origin[0], p[1] - self.origin[1]) for p in pts[::4])
                    if near < self.c['keepout_radius'] + 0.22:
                        cost += 5.0
                if cost < best_cost:
                    best, best_cost = (length, pts), cost
        if best:
            self.log(f'  planned path: {best[0]:.2f} m')
        return best[1] if best else None

    def _bearing(self, p):
        tx, ty = to_robot(self.get_pose(), *p)
        return abs(math.degrees(math.atan2(ty, tx)))

    def _check_cancel(self):
        if self.cancelled:
            raise KeyboardInterrupt('cancelled')

    def look_for(self, ref, radius, seconds):
        """Wait up to `seconds` for a detection near world point `ref`."""
        end = self.now() + seconds
        while True:
            self._check_cancel()
            hit = self.vision.nearest(ref, radius, self.c['detection_max_age'])
            if hit:
                return hit
            if self.now() >= end:
                return None
            self.sleep(0.1)

    # ------------------------------------------------------------------ pick
    def pick(self, idx):
        """One continuous approach (no stopping at a staging point), one measurement stop, one exact
        final move, then the grab. Returns (ok, notes)."""
        notes = []
        state = {'cup': self.cup_pos[idx], 'seen': False}

        def target():
            radius = 0.25 if state['seen'] else self.c['cup_match_radius']
            hit = self.vision.nearest(state['cup'], radius, 0.6)
            if hit:
                state['cup'] = (hit[0], hit[1])
                state['seen'] = True
            return state['cup']

        start = self.get_pose()

        def reached():
            p = self.get_pose()
            if math.hypot(p[0] - start[0], p[1] - start[1]) > 3.5:
                return True
            return self._dist(state['cup']) <= self.c['pick_fix_range']

        self.stage_cb(idx + 1, 'drive', 'driving to the cup')
        r = 'ok'
        if self._dist(state['cup']) > self.c['pick_fix_range'] - 0.02 or self._bearing(state['cup']) > 30.0:
            pts = self._plan_to(state['cup'], self.c['pick_fix_range'])
            if pts:
                r = self.motion.follow_path(pts, speed=self.c['drive_speed'], guard=True)
                if r not in ('ok', 'blocked'):
                    notes.append(f'path {r}')
                r = 'ok'
        if self._dist(state['cup']) > self.c['pick_fix_range']:
            r = self.motion.drive_to(target, tol=0.0, speed=self.c['drive_speed'], guard=True,
                                     timeout=60, stop_when=reached)
            if r == 'blocked':      # something ahead (maybe the cup itself): carry on slowly
                r = self.motion.drive_to(target, tol=0.0, speed=0.10, guard=False,
                                         timeout=30, stop_when=reached)
        self.log(f'  drive to cup: {r}')
        if r not in ('stopped', 'ok'):
            notes.append(f'drive to cup {r}')
        self._check_cancel()

        # measure the cup while standing still: median of several detections, converted to world coordinates
        self.stage_cb(idx + 1, 'look', 'measuring the cup position')
        self.sleep(0.5)
        samples = self._samples(state['cup'], 0.25, self.c['look_time'])
        creeps = 0
        while len(samples) < 2 and creeps < 2:
            creeps += 1
            self.log(f'  cup not visible; creeping forward ({creeps}/2)')
            self.motion.drive_straight(0.12, speed=0.10, guard=True)
            samples = self._samples(state['cup'], 0.30, 1.2)
        z_det = None
        if len(samples) >= 2:
            state['cup'] = (_median([s[0] for s in samples]), _median([s[1] for s in samples]))
            z_det = _median([s[2] for s in samples])
            self.cup_pos[idx] = state['cup']
            self.log(f'  cup measured at ({state["cup"][0]:.3f},{state["cup"][1]:.3f}) from {len(samples)} detections')
            # The cups sit on tape marks, so a big miss between the estimate and the measurement is mostly
            # the robot's start pose being off. Shift the not-yet-picked estimates by the same amount so
            # the next cups are approached directly instead of via a wandering search.
            est = self.cups[idx]
            dx, dy = state['cup'][0] - est[0], state['cup'][1] - est[1]
            if idx == 0 and 0.08 < math.hypot(dx, dy) < 0.8:
                for j in range(idx + 1, len(self.cup_pos)):
                    self.cup_pos[j] = (self.cups[j][0] + dx, self.cups[j][1] + dy)
                self.log(f'  start pose looks off by ({dx:+.2f},{dy:+.2f}) m; shifted the remaining cup estimates')
        else:
            notes.append('cup never seen, using estimate')
            self.log('  cup never seen - continuing with the estimated position')
        z = (z_det + self.c['pick_vertical_offset']) if z_det is not None else self.c['pick_z_default']

        # one exact straight move so the cup ends up pick_range away (dead reckoning over ~15 cm)
        bx, by = to_robot(self.get_pose(), *state['cup'])
        side = min(abs(by), 0.9 * self.c['pick_range'])
        forward = math.sqrt(max(self.c['pick_range'] ** 2 - side ** 2, 0.0025))
        move = bx - forward
        if abs(move) > 0.02:
            self.stage_cb(idx + 1, 'approach', f'final move {move:+.2f} m')
            self.motion.drive_straight(move, speed=0.08, guard=False)
        self._check_cancel()

        for adjust in range(4):
            bx, by = to_robot(self.get_pose(), *state['cup'])
            err = self.arm.check(bx, by + self.c['pick_lateral_offset'], z)
            if err is None or bx > 0.7 or bx < 0.05 or adjust == 3 or err.kind == 'limits':
                break
            step = 0.03 if err.kind == 'far' else -0.03
            self.log(f'  cup at x={bx:.2f} is {err.kind}; nudging {step:+.2f} m')
            self.motion.drive_straight(step, speed=0.08, guard=False)
        bx, by = to_robot(self.get_pose(), *state['cup'])
        self.stage_cb(idx + 1, 'grab', f'arm pick at base ({bx:.2f},{by:+.2f},{z:.2f})')
        ok, msg = self.arm.pick(bx, by + self.c['pick_lateral_offset'], z)
        self.log(f'  pick: {msg}')
        if not ok:
            notes.append(msg)
            return False, notes

        if self.c['verify_pick'] and len(samples) >= 2:
            # the camera cannot see anything closer than ~0.3 m, so back off a little before looking
            self.motion.drive_straight(-0.18, speed=0.12, guard=False)
            self.sleep(0.5)
            left = self._samples(state['cup'], 0.08, 1.0, zmax=0.16)
            if len(left) >= 2:
                self.log('  verify: the cup is still on the floor - grab failed')
                notes.append('cup still on floor after grab')
                return False, notes
            self.log('  verify: floor spot is clear')
        return True, notes

    def _samples(self, ref, radius, seconds, zmax=None):
        """Wait `seconds` while collecting detections near `ref`; returns [(x, y, z), ...]."""
        end = self.now() + seconds
        out = []
        while self.now() < end:
            self._check_cancel()
            out = self.vision.samples(ref, radius, min(seconds, 1.0) + 0.3, zmax)
            if len(out) >= 6:
                break
            self.sleep(0.1)
        return out

    # ----------------------------------------------------------------- place
    def place(self, idx):
        """Place without driving when the slot is already within the arm's reach in front of the robot,
        otherwise drive straight at it until it is, then place and back off a little."""
        notes = []
        slot = self.slots[idx]
        z = self.c['slot_heights'][idx]
        rng = self.c['place_range']
        self.stage_cb(idx + 1, 'carry', 'positioning at the pyramid')
        bx, by = to_robot(self.get_pose(), *slot)
        bearing = abs(math.degrees(math.atan2(by, bx)))
        if not (bearing <= self.c['place_max_bearing_deg'] and bx > 0.1
                and self.arm.check(bx, by, z) is None):
            lim = float(self.c['place_max_bearing_deg']) - 5.0
            pts = self._plan_to(slot, rng, offsets=(-lim, -lim / 2, 0.0, lim / 2, lim))
            if pts:
                self.motion.follow_path(pts, speed=self.c['drive_speed'], guard=True)
            r = self.motion.drive_to(slot, tol=0.0, speed=self.c['drive_speed'], guard=True, timeout=60,
                                     stop_when=lambda: self._dist(slot) <= rng)
            if r == 'blocked':
                r = self.motion.drive_to(slot, tol=0.0, speed=0.10, guard=False, timeout=30,
                                         stop_when=lambda: self._dist(slot) <= rng)
            r = 'ok' if r == 'stopped' else r
            self.log(f'  drive to pyramid: {r}')
            if r != 'ok':
                notes.append(f'pyramid drive {r}')
            self.sleep(0.3)
        else:
            self.log(f'  slot already in reach (x={bx:.2f}, y={by:+.2f}); not driving')
        self._check_cancel()
        for adjust in range(4):
            bx, by = to_robot(self.get_pose(), *slot)
            err = self.arm.check(bx, by, z)
            if err is None or bx > 0.7 or bx < 0.05 or adjust == 3 or err.kind == 'limits':
                break
            step = 0.03 if err.kind == 'far' else -0.03
            self.log(f'  slot at x={bx:.2f} is {err.kind}; nudging {step:+.2f} m')
            self.motion.drive_straight(step, speed=0.08, guard=False)
        bx, by = to_robot(self.get_pose(), *slot)
        self.stage_cb(idx + 1, 'place', f'arm place at base ({bx:.2f},{by:+.2f},{z:.2f})')
        ok, msg = self.arm.place(bx, by, z)
        if not ok:
            notes.append(msg)
        self.log(f'  place: {msg}')
        if self.c['retreat_distance'] > 0:
            self.motion.drive_straight(-self.c['retreat_distance'], speed=0.12, guard=False)
        return ok, notes

    # ------------------------------------------------------------------- run
    def run(self):
        results = []
        self.arm.stow(self.arm.c['open_grip'])
        for idx in [int(i) - 1 for i in self.c['pick_order']]:
            n = idx + 1
            rec = {'cup': n, 'pick': False, 'place': False, 'notes': []}
            results.append(rec)
            try:
                self.log(f'=== cup {n}: pick ===')
                for attempt in range(1, int(self.c['pick_attempts']) + 1):
                    ok, notes = self.pick(idx)
                    rec['notes'] += notes
                    rec['pick'] = ok
                    if ok:
                        break
                    self.log(f'  pick attempt {attempt} failed')
                    self.arm.stow(self.arm.c['open_grip'])
                if rec['pick'] or self.c['place_after_failed_pick']:
                    self.log(f'=== cup {n}: place ===')
                    ok, notes = self.place(idx)
                    rec['notes'] += notes
                    rec['place'] = ok
                else:
                    rec['notes'].append('place skipped (pick failed)')
            except KeyboardInterrupt:
                rec['notes'].append('cancelled')
                self.motion.stop()
                break
            except Exception as err:               # keep going: one bad cup must not stop the rest
                self.log(f'  ERROR in cup {n}: {type(err).__name__}: {err}')
                rec['notes'].append(f'exception {err}')
                self.motion.stop()
                if not self.c['continue_on_failure']:
                    break
            if not (rec['pick'] and rec['place']) and not self.c['continue_on_failure']:
                break
        self.arm.stow(self.arm.c['open_grip'])
        return results

    @staticmethod
    def summary(results):
        parts = []
        for r in results:
            s = f"cup {r['cup']}: pick {'OK' if r['pick'] else 'FAILED'}, place {'OK' if r['place'] else 'FAILED'}"
            if r['notes']:
                s += ' (' + '; '.join(r['notes']) + ')'
            parts.append(s)
        return ' | '.join(parts)
