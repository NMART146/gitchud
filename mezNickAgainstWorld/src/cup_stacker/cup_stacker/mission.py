"""Three-cup pyramid mission. ROS-free; talks to the robot through Motion / Arm / Vision objects."""
import math
import time

from .geometry import detour, to_robot, to_world, unit

DEFAULTS = {
    # --- where things are (world frame = the map frame of your pyramid.yaml) ---
    'start_pose': [-3.6886, -2.6476, 0.6399],            # x, y, yaw(rad) the robot is placed at
    'cup_estimates': [-2.64, -2.33, -2.85, -2.08, -3.14, -1.77],   # cup1 x,y, cup2 x,y, cup3 x,y
    'pick_order': [1, 2, 3],
    # Pyramid: origin = centre of the two bottom cups. axis_deg < -900 means "face it from the start pose".
    'pyramid_origin': [-2.31, -2.70],
    'pyramid_axis_deg': -999.0,
    'slot_offsets': [0.0, 0.06, 0.0, -0.06, 0.0, 0.0],   # per cup [u(forward), v(left)] in the pyramid frame
    'slot_heights': [0.05, 0.05, 0.13],                   # arm target z for cup 1, 2, 3 (m above floor)
    'keepout_radius': 0.30,                               # stay this far from the stack when fetching cups
    # --- driving ---
    'drive_speed': 0.15,
    'approach_speed': 0.10,
    'stage_distance': 0.60,                               # stop this far short of an estimated cup first
    'pick_range': 0.29,                                   # base-to-cup distance used for the grab
    'park_distance': 0.27,                                # base-to-slot distance used for the place
    'retreat_distance': 0.30,                             # reverse after each place
    'cup_match_radius': 0.50,                             # accept a detection this close to the estimate
    'detection_max_age': 1.5,
    'look_time': 3.0,
    # --- arm target tuning (same meaning as the old sequencer) ---
    'pick_lateral_offset': 0.06,
    'pick_vertical_offset': -0.0858,
    'pick_z_default': 0.02,
    # --- behaviour ---
    'pick_attempts': 2,
    'place_after_failed_pick': True,
    'continue_on_failure': True,
}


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
        ax = self.c['pyramid_axis_deg']
        if ax < -900:
            sx, sy = self.c['start_pose'][0], self.c['start_pose'][1]
            self.u = unit(self.origin[0] - sx, self.origin[1] - sy)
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
        park = self.park_point()
        self.log(f'parking point    : ({park[0]:.2f}, {park[1]:.2f})')
        for k in range(3):
            z = self.c['slot_heights'][k]
            bx, by = self.c['park_distance'] + self.c['slot_offsets'][2 * k], -self.c['slot_offsets'][2 * k + 1]
            err = self.arm.check(bx, by, z)
            self.log(f'place slot {k + 1}     : base-frame ({bx:.2f},{by:+.2f},{z:.2f}) '
                     f'{"reachable" if err is None else "NOT reachable: " + str(err)}')
        for x in (0.24, 0.27, 0.30, 0.33):
            err = self.arm.check(x, 0.0, self.c['pick_z_default'])
            self.log(f'pick at x={x:.2f}    : {"reachable" if err is None else "NOT reachable: " + str(err)}')
        self.log('----------------------------')

    def park_point(self):
        d = self.c['park_distance']
        return self.origin[0] - self.u[0] * d, self.origin[1] - self.u[1] * d

    # --------------------------------------------------------------- helpers
    def _dist(self, p):
        pose = self.get_pose()
        return math.hypot(p[0] - pose[0], p[1] - pose[1])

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
        est = self.cups[idx]
        notes = []
        pose = self.get_pose()
        keep = (self.origin, self.c['keepout_radius'])

        # 1. staging: stop short of the estimate and look for the cup
        ax, ay = unit(est[0] - pose[0], est[1] - pose[1])
        stage = (est[0] - ax * self.c['stage_distance'], est[1] - ay * self.c['stage_distance'])
        if self._dist(stage) > 0.15:
            self.stage_cb(idx + 1, 'drive', f'to staging point ({stage[0]:.2f},{stage[1]:.2f})')
            via = detour((pose[0], pose[1]), stage, keep[0], keep[1])
            r = 'ok'
            if via:
                r = self.motion.drive_to(via, tol=0.15, speed=self.c['drive_speed'])
                pose = self.get_pose()
            if r == 'ok':
                r = self.motion.follow_line((pose[0], pose[1]), stage, speed=self.c['drive_speed'])
            self.log(f'  staging drive: {r}')
            if r != 'ok':
                notes.append(f'staging drive {r}')
        self._check_cancel()

        # 2. find the cup
        self.stage_cb(idx + 1, 'look', 'looking for the cup')
        cup = self.look_for(est, self.c['cup_match_radius'], self.c['look_time'])
        creeps = 0
        while cup is None and creeps < 2:
            creeps += 1
            self.log(f'  cup not visible; creeping forward ({creeps}/2)')
            self.motion.drive_straight(0.15, speed=0.10, guard=True)
            cup = self.look_for(est, self.c['cup_match_radius'], 1.5)
        if cup is None:
            notes.append('cup never seen, using estimate')
            self.log('  cup never seen - continuing with the estimated position')
            cup = est
        else:
            self.log(f'  cup seen at ({cup[0]:.2f},{cup[1]:.2f}), {math.hypot(cup[0]-est[0], cup[1]-est[1]):.2f} m from estimate')

        # 3. final approach, following the camera when it sees the cup, odometry when it does not
        self.stage_cb(idx + 1, 'approach', 'closing on the cup')
        state = {'cup': cup}
        start_pose = self.get_pose()

        def target():
            hit = self.vision.nearest(state['cup'], 0.20, 0.6)
            if hit:
                state['cup'] = (hit[0], hit[1])
            return state['cup']

        def close_enough():
            p = self.get_pose()
            if math.hypot(p[0] - start_pose[0], p[1] - start_pose[1]) > 1.6:
                return True
            return self._dist(state['cup']) <= self.c['pick_range']

        r = self.motion.drive_to(target, tol=0.0, speed=self.c['approach_speed'], guard=False,
                                 timeout=40, stop_when=close_enough)
        self.log(f'  approach: {r}')
        if r not in ('stopped', 'ok'):
            notes.append(f'approach {r}')
        self._check_cancel()

        # 4. settle, refresh, grab
        self.sleep(0.5)
        hit = self.vision.nearest(state['cup'], 0.20, 1.0)
        z_det = None
        if hit:
            state['cup'] = (hit[0], hit[1])
            z_det = hit[2]
        z = (z_det + self.c['pick_vertical_offset']) if z_det is not None else self.c['pick_z_default']
        for adjust in range(4):
            bx, by = to_robot(self.get_pose(), *state['cup'])
            err = self.arm.check(bx, by + self.c['pick_lateral_offset'], z)
            if err is None:
                break
            if bx > 0.7 or bx < 0.05 or adjust == 3 or err.kind == 'limits':
                break
            step = 0.03 if err.kind == 'far' else -0.03
            self.log(f'  cup at x={bx:.2f} is {err.kind}; nudging {step:+.2f} m')
            self.motion.drive_straight(step, speed=0.08, guard=False)
        bx, by = to_robot(self.get_pose(), *state['cup'])
        self.stage_cb(idx + 1, 'grab', f'arm pick at base ({bx:.2f},{by:+.2f},{z:.2f})')
        ok, msg = self.arm.pick(bx, by + self.c['pick_lateral_offset'], z)
        if not ok:
            notes.append(msg)
        self.log(f'  pick: {msg}')
        return ok, notes

    # ----------------------------------------------------------------- place
    def place(self, idx):
        notes = []
        slot = self.slots[idx]
        z = self.c['slot_heights'][idx]
        park = self.park_point()
        pre = (park[0] - self.u[0] * 1.0, park[1] - self.u[1] * 1.0)
        self.stage_cb(idx + 1, 'carry', 'driving to the pyramid')
        for attempt in range(3):
            pose = self.get_pose()
            r = 'ok'
            if self._dist(pre) > 0.35 and attempt == 0:
                via = detour((pose[0], pose[1]), pre, self.origin, self.c['keepout_radius'] * 0.8)
                if via:
                    r = self.motion.drive_to(via, tol=0.15, speed=self.c['drive_speed'])
                if r == 'ok':
                    r = self.motion.drive_to(pre, tol=0.20, speed=self.c['drive_speed'])
            if r == 'ok':
                start = pre if self._dist(pre) < 0.5 or attempt > 0 else self.get_pose()[:2]
                r = self.motion.follow_line(start if attempt else pre, park, speed=self.c['drive_speed'], tol=0.05)
            self.log(f'  pyramid drive (try {attempt + 1}): {r}')
            if r != 'ok':
                notes.append(f'pyramid drive {r}')
                break
            self.sleep(0.4)
            bx, by = to_robot(self.get_pose(), *slot)
            bearing = abs(math.degrees(math.atan2(by, bx)))
            if bearing < 35 and 0.15 < bx < 0.40:
                break
            self.log(f'  parked badly (slot at x={bx:.2f} y={by:+.2f}, bearing {bearing:.0f} deg); backing out and retrying')
            self.motion.drive_straight(-0.6, speed=0.10, guard=False)
        self._check_cancel()
        for adjust in range(4):
            bx, by = to_robot(self.get_pose(), *slot)
            err = self.arm.check(bx, by, z)
            if err is None:
                break
            if bx > 0.7 or bx < 0.05 or adjust == 3 or err.kind == 'limits':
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
        self.motion.drive_straight(-self.c['retreat_distance'], speed=0.10, guard=False)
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
