"""Pure-math helpers. No ROS imports, so they can be unit-tested anywhere."""
import math


def wrap(a):
    """Wrap an angle to (-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def compose(a, b):
    """Pose b expressed in frame a -> pose in a's parent. Poses are (x, y, yaw)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-(c * a[0] + s * a[1]), s * a[0] - c * a[1], wrap(-a[2]))


def to_robot(pose, x, y):
    """World point (x, y) -> robot frame (forward, left)."""
    dx, dy = x - pose[0], y - pose[1]
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return c * dx + s * dy, -s * dx + c * dy


def to_world(pose, fx, fy):
    """Robot-frame point (forward, left) -> world."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return pose[0] + c * fx - s * fy, pose[1] + s * fx + c * fy


def unit(dx, dy):
    d = math.hypot(dx, dy)
    if d < 1e-9:
        return 1.0, 0.0
    return dx / d, dy / d


def reachable_forward(tx, ty, rmin):
    """Can a car with minimum turning radius rmin drive FORWARD to robot-frame (tx, ty)?

    A point inside either minimum-radius turning circle cannot be reached.
    """
    if tx < 0 and math.hypot(tx, ty) < 2 * rmin:
        return False
    return tx * tx + (abs(ty) - rmin) ** 2 >= rmin * rmin - 1e-9


def pursuit_curvature(tx, ty):
    """Curvature (1/m, left positive) of the circle through the origin, tangent to
    the robot's x axis, passing through robot-frame (tx, ty). Valid for forward and
    reverse driving: yaw_rate = v * curvature in both cases."""
    d2 = tx * tx + ty * ty
    if d2 < 1e-9:
        return 0.0
    return 2.0 * ty / d2


def detour(start, goal, keepout, radius, margin=0.08):
    """If the segment start->goal passes within `radius` of the keep-out point,
    return one extra waypoint that goes around it, else None."""
    sx, sy = start
    gx, gy = goal
    kx, ky = keepout
    vx, vy = gx - sx, gy - sy
    l2 = vx * vx + vy * vy
    if l2 < 1e-9:
        return None
    t = max(0.0, min(1.0, ((kx - sx) * vx + (ky - sy) * vy) / l2))
    px, py = sx + t * vx, sy + t * vy
    d = math.hypot(px - kx, py - ky)
    if d >= radius:
        return None
    if 0.0 < t < 1.0 and d > 1e-6:
        ox, oy = (px - kx) / d, (py - ky) / d
    else:                                  # endpoint inside the zone, or dead centre
        ox, oy = unit(-vy, vx)
    r = radius + margin
    return kx + ox * r, ky + oy * r
