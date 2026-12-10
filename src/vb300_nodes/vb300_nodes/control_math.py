import math


def wrap_angle(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def select_forward_target(points, px, py, yaw, lookahead):
    last_forward = None
    cos_yaw = math.cos(yaw)
    sin_yaw = math.sin(yaw)
    for x, y in points:
        dx = x - px
        dy = y - py
        forward = dx * cos_yaw + dy * sin_yaw
        if forward <= 0.0:
            continue
        last_forward = (x, y)
        if math.hypot(dx, dy) > lookahead:
            return last_forward
    return last_forward


def distance_to_route(points, px, py):
    if not points:
        return None
    if len(points) == 1:
        return math.hypot(points[0][0] - px, points[0][1] - py)
    return min(_point_to_segment_distance(px, py, a, b)
               for a, b in zip(points, points[1:]))


def _point_to_segment_distance(px, py, a, b):
    ax, ay = a
    bx, by = b
    dx = bx - ax
    dy = by - ay
    length_sq = dx * dx + dy * dy
    if length_sq < 1e-9:
        return math.hypot(px - ax, py - ay)
    ratio = ((px - ax) * dx + (py - ay) * dy) / length_sq
    ratio = max(0.0, min(1.0, ratio))
    return math.hypot(px - (ax + ratio * dx), py - (ay + ratio * dy))


def limit_steer_rate(value, previous, max_rate, dt=0.02):
    max_delta = max_rate * dt
    return max(previous - max_delta, min(previous + max_delta, value))
