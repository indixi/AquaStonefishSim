"""Planar convex polygon operations in world_ned coordinates."""

import math


def number(x):
    return isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x)


def cross(a, b, p):
    return (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])


def edges(vertices):
    return zip(vertices, vertices[1:] + vertices[:1])


def area(vertices):
    return abs(sum(cross(vertices[0], a, b) for a, b in edges(vertices))) / 2


def check_polygon(vertices):
    if not isinstance(vertices, (list, tuple)) or len(vertices) < 3:
        raise ValueError("a polygon needs at least three vertices")
    if any(
        not isinstance(p, (list, tuple)) or len(p) != 2 or not all(map(number, p))
        for p in vertices
    ):
        raise ValueError("invalid vertex")
    # Strict support half-planes also reject self-intersecting stars.
    orientation = 1 if cross(*vertices[:3]) > 0 else -1
    for i, (a, b) in enumerate(edges(vertices)):
        if any(
            orientation * cross(a, b, p) <= 1e-12
            for j, p in enumerate(vertices)
            if j not in (i, (i + 1) % len(vertices))
        ):
            raise ValueError(
                "vertices must form a strictly convex polygon in boundary order"
            )


def point_in_region(point, vertices):
    turns = [cross(a, b, point) for a, b in edges(vertices)]
    return min(turns) >= -1e-10 or max(turns) <= 1e-10


def separation(first, second):
    """Maximum separating-axis clearance, a lower bound on Euclidean clearance."""
    gaps = []
    for polygon in (first, second):
        for a, b in edges(polygon):
            dx, dy = b[0] - a[0], b[1] - a[1]
            length = math.hypot(dx, dy)
            u, v = -dy / length, dx / length
            lo = [x * u + y * v for x, y in first]
            hi = [x * u + y * v for x, y in second]
            gaps.append(max(min(lo) - max(hi), min(hi) - max(lo)))
    return max(gaps)


def check_bounds(bounds):
    if (
        not isinstance(bounds, (tuple, list))
        or len(bounds) != 4
        or not all(map(number, bounds))
        or bounds[1] <= bounds[0]
        or bounds[3] <= bounds[2]
    ):
        raise ValueError("invalid world bounds")


def inside(p, bounds, tolerance=0):
    return (
        bounds[0] - tolerance <= p[0] <= bounds[1] + tolerance
        and bounds[2] - tolerance <= p[1] <= bounds[3] + tolerance
    )
