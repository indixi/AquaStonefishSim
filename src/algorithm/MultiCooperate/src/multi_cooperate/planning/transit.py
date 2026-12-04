"""Collision-checked transit through the space between closed convex search regions."""

import math

from multi_cooperate.planning.astar import astar
from multi_cooperate.regions.geometry import (
    check_bounds,
    check_polygon,
    cross,
    edges,
    inside,
    number,
)


class ConvexObstacle:
    def __init__(self, vertices):
        check_polygon(vertices)
        direction = 1 if cross(*vertices[:3]) > 0 else -1
        self.faces = []
        for a, b in edges(vertices):
            dx, dy = b[0] - a[0], b[1] - a[1]
            length = math.hypot(dx, dy)
            normal = direction * dy / length, -direction * dx / length
            self.faces.append((a, b, normal))
        xs, ys = zip(*vertices)
        self.bounds = min(xs), max(xs), min(ys), max(ys)

    def intersects(self, a, b):
        """Clip the closed segment to all convex half-planes, including tangencies."""
        eps = 1e-11
        xmin, xmax, ymin, ymax = self.bounds
        if (
            max(a[0], b[0]) < xmin - eps
            or min(a[0], b[0]) > xmax + eps
            or max(a[1], b[1]) < ymin - eps
            or min(a[1], b[1]) > ymax + eps
        ):
            return False
        first, last = 0.0, 1.0
        for p, _, (nx, ny) in self.faces:
            d0 = (a[0] - p[0]) * nx + (a[1] - p[1]) * ny - eps
            d1 = (b[0] - p[0]) * nx + (b[1] - p[1]) * ny - eps
            if min(d0, d1) > 0:
                return False
            if d0 > 0:
                first = max(first, d0 / (d0 - d1))
            elif d1 > 0:
                last = min(last, d0 / (d0 - d1))
            if first > last:
                return False
        return True

    def portals(self, point):
        """Exterior points just beyond the perpendicular projections on each face."""
        for a, b, (nx, ny) in self.faces:
            dx, dy = b[0] - a[0], b[1] - a[1]
            along = ((point[0] - a[0]) * dx + (point[1] - a[1]) * dy) / (
                dx * dx + dy * dy
            )
            along = max(0.0, min(1.0, along))
            yield [a[0] + along * dx + 1e-8 * nx, a[1] + along * dy + 1e-8 * ny]


def access_options(point, obstacles, bounds):
    containing = [o for o in obstacles if o.intersects(point, point)]
    if not containing:
        return [list(point)]
    if len(containing) != 1:
        raise ValueError("transit endpoint touches multiple search regions")
    own = containing[0]
    options = [
        p
        for p in own.portals(point)
        if inside(p, bounds)
        and not own.intersects(p, p)
        and all(not o.intersects(point, p) for o in obstacles if o is not own)
    ]
    if not options:
        raise ValueError("no transit path from endpoint to exterior of search region")
    return sorted(options, key=lambda p: math.dist(point, p))


def shortcut(points, clear):
    result = [points[0]]
    i = 0
    while i < len(points) - 1:
        j = len(points) - 1
        while j > i + 1 and not clear(points[i], points[j]):
            j -= 1
        result.append(points[j])
        i = j
    return result


def route_transit(start, goal, regions, bounds, resolution, smooth=True):
    """Plan between exact endpoints. Only the first/last access segment may
    intersect its endpoint's own region. All other segments avoid closed polygons.
    """
    check_bounds(bounds)
    if not number(resolution) or resolution <= 0:
        raise ValueError("positive grid resolution required")
    for p in (start, goal):
        if len(p) != 2 or not all(map(number, p)) or not inside(p, bounds):
            raise ValueError("endpoint outside grid")
    if list(start) == list(goal):
        return [list(start)]
    obstacles = [ConvexObstacle(r["vertices"]) for r in regions]

    def clear(a, b):
        return all(not obstacle.intersects(a, b) for obstacle in obstacles)

    origins = access_options(start, obstacles, bounds)
    destinations = access_options(goal, obstacles, bounds)
    portals = [(p, q) for p in origins for q in destinations]
    # Prefer the shortest total access through endpoint regions. If the nearest
    # face opens into an unreachable component, try the remaining faces.
    portals.sort(key=lambda pq: math.dist(start, pq[0]) + math.dist(goal, pq[1]))
    for p, q in portals:
        try:
            points = astar(p, q, bounds, resolution, edge_clear=clear)
        except ValueError:
            continue
        if smooth:
            points = shortcut(points, clear)
        if points[0] != list(start):
            points.insert(0, list(start))
        if points[-1] != list(goal):
            points.append(list(goal))
        return points
    raise ValueError(
        "no transit path around search regions at the configured resolution"
    )
