"""Tiny kinematic Ackermann simulator with a virtual clock (no ROS)."""
import math


class SimBot:
    def __init__(self, pose=(0.0, 0.0, 0.0), wheelbase=0.21, max_steer=0.5, dead_below=0.05):
        self.x, self.y, self.yaw = pose
        self.t = 0.0
        self.v = 0.0
        self.w = 0.0
        self.L = wheelbase
        self.max_steer = max_steer
        self.dead_below = dead_below       # motors do not turn below this speed
        self.log = []

    def send(self, v, w):
        self.cv, self.cw = v, w

    def sleep(self, dt):
        n = max(1, int(dt / 0.005))
        h = dt / n
        for _ in range(n):
            v = getattr(self, 'cv', 0.0)
            w = getattr(self, 'cw', 0.0)
            if abs(v) < self.dead_below:
                v = 0.0
            if abs(v) > 1e-6:
                steer = math.atan(self.L * w / v)
                steer = max(-self.max_steer, min(self.max_steer, steer))
                w = v * math.tan(steer) / self.L
            else:
                w = 0.0
            self.x += v * math.cos(self.yaw) * h
            self.y += v * math.sin(self.yaw) * h
            self.yaw += w * h
            self.t += h

    def now(self):
        return self.t

    def pose(self):
        return (self.x, self.y, math.atan2(math.sin(self.yaw), math.cos(self.yaw)))
