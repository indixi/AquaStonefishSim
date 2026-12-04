"""Dubins CSC and CCC curves with exact workspace and length checks."""

import math

from multi_cooperate.regions.geometry import inside

TAU = 2 * math.pi


def circle(p, heading, sign, radius):
    return (
        p[0] - sign * radius * math.sin(heading),
        p[1] + sign * radius * math.cos(heading),
    )


def arc(start, end, center, sign):
    a = math.atan2(start[1] - center[1], start[0] - center[0])
    b = math.atan2(end[1] - center[1], end[0] - center[0])
    angle = (sign * (b - a)) % TAU
    if angle > TAU - 1e-11:
        angle = 0.0
    return ("arc", start, end, center, a, sign, angle)


def primitives(start, h0, end, h1, r):
    for s in (1, -1):
        c = circle(start, h0, s, r)
        for t in (1, -1):
            d = circle(end, h1, t, r)
            dx, dy = d[0] - c[0], d[1] - c[1]
            length = math.hypot(dx, dy)
            if length < 1e-12:
                if s == t:
                    yield [arc(start, end, c, s)]
                continue
            alpha = math.atan2(dy, dx)
            offset = (t - s) * r / length
            if abs(offset) <= 1 + 1e-12:
                heading = alpha - math.asin(max(-1, min(1, offset)))
                a, b = circle(c, heading, -s, r), circle(d, heading, -t, r)
                yield [arc(start, a, c, s), ("line", a, b), arc(b, end, d, t)]
            if s != t or length > 4 * r + 1e-12:
                continue
            # Middle circle touches both endpoint circles externally.
            altitude = math.sqrt(max(0, (2 * r) ** 2 - (length / 2) ** 2))
            for side in (-1, 1):
                m = (
                    (c[0] + d[0]) / 2 - side * altitude * dy / length,
                    (c[1] + d[1]) / 2 + side * altitude * dx / length,
                )
                a = ((c[0] + m[0]) / 2, (c[1] + m[1]) / 2)
                b = ((d[0] + m[0]) / 2, (d[1] + m[1]) / 2)
                yield [arc(start, a, c, s), arc(a, b, m, -s), arc(b, end, d, s)]


def metrics(parts, r):
    straight = sum(
        math.hypot(b[0] - a[0], b[1] - a[1])
        for kind, a, b, *_ in parts
        if kind == "line"
    )
    angle = sum(p[-1] for p in parts if p[0] == "arc")
    return straight, angle, straight + r * angle


def in_bounds(parts, r, bounds):
    if bounds is None:
        return True
    for kind, a, b, *rest in parts:
        if not all(inside(p, bounds, 1e-10) for p in (a, b)):
            return False
        if kind == "arc":
            c, theta, sign, angle = rest
            for cardinal in (0, math.pi / 2, math.pi, 3 * math.pi / 2):
                if (sign * (cardinal - theta)) % TAU <= angle:
                    p = [c[0] + r * math.cos(cardinal), c[1] + r * math.sin(cardinal)]
                    if not inside(p, bounds, 1e-10):
                        return False
    return True


def connect(start, h0, end, h1, r, bounds):
    options = [p for p in primitives(start, h0, end, h1, r) if in_bounds(p, r, bounds)]
    if not options:
        raise ValueError("no fixed-radius connector inside world bounds")
    return min(options, key=lambda p: metrics(p, r)[2])


def sample(parts, r, step):
    points = [list(parts[0][1])]
    for kind, a, b, *rest in parts:
        if kind == "line":
            length = math.hypot(b[0] - a[0], b[1] - a[1])
        else:
            c, theta, sign, angle = rest
            length = r * angle
        if length <= 1e-12:
            continue
        count = math.ceil(length / step)
        for i in range(1, count):
            f = i / count
            if kind == "line":
                p = [a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1])]
            else:
                t = theta + f * sign * angle
                p = [c[0] + r * math.cos(t), c[1] + r * math.sin(t)]
            points.append(p)
        points.append(list(b))
    return points
