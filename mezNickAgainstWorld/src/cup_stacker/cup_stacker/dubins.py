"""Shortest forward-only path for a car with a minimum turning radius (Dubins paths). No ROS imports."""
import math

_TWO_PI = 2 * math.pi


def _mod2pi(a):
    return a - _TWO_PI * math.floor(a / _TWO_PI)


def _words(alpha, beta, d):
    sa, sb, ca, cb = math.sin(alpha), math.sin(beta), math.cos(alpha), math.cos(beta)
    cab = math.cos(alpha - beta)
    out = {}
    p_sq = 2 + d * d - 2 * cab + 2 * d * (sa - sb)
    if p_sq >= 0:
        t1 = math.atan2(cb - ca, d + sa - sb)
        out['LSL'] = (_mod2pi(-alpha + t1), math.sqrt(p_sq), _mod2pi(beta - t1))
    p_sq = 2 + d * d - 2 * cab + 2 * d * (sb - sa)
    if p_sq >= 0:
        t1 = math.atan2(ca - cb, d - sa + sb)
        out['RSR'] = (_mod2pi(alpha - t1), math.sqrt(p_sq), _mod2pi(-beta + t1))
    p_sq = -2 + d * d + 2 * cab + 2 * d * (sa + sb)
    if p_sq >= 0:
        p = math.sqrt(p_sq)
        t0 = math.atan2(-ca - cb, d + sa + sb) - math.atan2(-2.0, p)
        out['LSR'] = (_mod2pi(-alpha + t0), p, _mod2pi(-_mod2pi(beta) + t0))
    p_sq = -2 + d * d + 2 * cab - 2 * d * (sa + sb)
    if p_sq >= 0:
        p = math.sqrt(p_sq)
        t0 = math.atan2(ca + cb, d - sa - sb) - math.atan2(2.0, p)
        out['RSL'] = (_mod2pi(alpha - t0), p, _mod2pi(beta - t0))
    t0 = (6 - d * d + 2 * cab + 2 * d * (sa - sb)) / 8
    if abs(t0) <= 1:
        p = _mod2pi(_TWO_PI - math.acos(t0))
        t = _mod2pi(alpha - math.atan2(ca - cb, d - sa + sb) + _mod2pi(p / 2))
        out['RLR'] = (t, p, _mod2pi(alpha - beta - t + _mod2pi(p)))
    t0 = (6 - d * d + 2 * cab + 2 * d * (-sa + sb)) / 8
    if abs(t0) <= 1:
        p = _mod2pi(_TWO_PI - math.acos(t0))
        t = _mod2pi(-alpha - math.atan2(ca - cb, d + sa - sb) + p / 2)
        out['LRL'] = (t, p, _mod2pi(_mod2pi(beta) - alpha - t + _mod2pi(p)))
    return out


def shortest(start, goal, rho):
    """start, goal = (x, y, yaw). Returns (length_m, word, (t, p, q)) or None."""
    dx, dy = goal[0] - start[0], goal[1] - start[1]
    d = math.hypot(dx, dy) / rho
    theta = math.atan2(dy, dx) if d > 1e-9 else 0.0
    alpha = _mod2pi(start[2] - theta)
    beta = _mod2pi(goal[2] - theta)
    best = None
    for word, (t, p, q) in _words(alpha, beta, d).items():
        total = (t + p + q) * rho
        if best is None or total < best[0]:
            best = (total, word, (t, p, q))
    return best


def sample(start, rho, word, lengths, step=0.05):
    """Points [(x, y, yaw), ...] along the path, one every `step` metres."""
    x, y, yaw = start
    pts = [(x, y, yaw)]
    for kind, seg in zip(word, lengths):
        remaining = seg * rho
        while remaining > 1e-9:
            h = min(step, remaining)
            if kind == 'S':
                x += h * math.cos(yaw)
                y += h * math.sin(yaw)
            else:
                sign = 1.0 if kind == 'L' else -1.0
                ny = yaw + sign * h / rho
                x += sign * rho * (math.sin(ny) - math.sin(yaw))
                y -= sign * rho * (math.cos(ny) - math.cos(yaw))
                yaw = ny
            remaining -= h
            pts.append((x, y, yaw))
    return pts


def path(start, goal, rho, step=0.05):
    """Convenience: (length, points) of the shortest path, or None."""
    best = shortest(start, goal, rho)
    if best is None:
        return None
    return best[0], sample(start, rho, best[1], best[2], step)
