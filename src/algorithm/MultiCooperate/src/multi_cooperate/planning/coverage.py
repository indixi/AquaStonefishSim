import math

from multi_cooperate.planning.parameters import check_planning
from multi_cooperate.planning.turns import connect, in_bounds, metrics, sample
from multi_cooperate.regions.geometry import check_polygon, edges, check_bounds


def frame(vertices):
    candidates = []
    for a, b in edges(vertices):
        theta = math.atan2(b[1] - a[1], b[0] - a[0]) % math.pi
        u, v = math.cos(theta), math.sin(theta)
        ordinates = [-x * v + y * u for x, y in vertices]
        candidates.append((max(ordinates) - min(ordinates), theta))
    return min(candidates)[1]


def scanlines(vertices, planning):
    theta = frame(vertices)
    u, v = math.cos(theta), math.sin(theta)
    poly = [(x * u + y * v, -x * v + y * u) for x, y in vertices]
    low, high = min(y for x, y in poly), max(y for x, y in poly)
    sw = planning["sw"]
    ds = sw * (1 - planning["overlap"])
    count = math.ceil((high - low) / ds)
    centers = (
        [(low + high) / 2]
        if count == 1
        else [low + ds / 2 + i * (high - low - ds) / (count - 1) for i in range(count)]
    )
    lines = []
    for i, y in enumerate(centers):
        bottom = low if i == 0 else (centers[i - 1] + y) / 2
        top = high if i == count - 1 else (centers[i + 1] + y) / 2
        # Project the complete strip; the perpendicular foot of every point
        # in this strip then lies on the finite scan segment.
        xs = [x for x, t in poly if bottom - 1e-12 <= t <= top + 1e-12]
        for (x1, t1), (x2, t2) in edges(poly):
            for cut in (bottom, top):
                if min(t1, t2) < cut < max(t1, t2):
                    xs.append(x1 + (cut - t1) * (x2 - x1) / (t2 - t1))
        lines.append([[x * u - y * v, x * v + y * u] for x in (min(xs), max(xs))])
    return theta, lines


def plan_coverage(vertices, mode, planning, bounds=None):
    check_polygon(vertices)
    check_planning(planning)
    if bounds is not None:
        check_bounds(bounds)
    if type(mode) is not int or mode not in (1, 2, 3, 4):
        raise ValueError("coverage mode must be 1, 2, 3 or 4")
    theta, lines = scanlines(vertices, planning)
    if mode >= 3:
        lines.reverse()
    parts = []
    r = planning["turn_radius"]
    for i, line in enumerate(lines):
        reverse = (i + (mode in (2, 4))) % 2
        start, end = reversed(line) if reverse else line
        heading = theta + reverse * math.pi
        if parts:
            parts.extend(connect(parts[-1][2], last_heading, start, heading, r, bounds))
        parts.append(("line", start, end))
        last_heading = heading
    if not in_bounds(parts, r, bounds):
        raise ValueError("scan extends outside world bounds")
    straight, angle, length = metrics(parts, r)
    points = sample(parts, r, planning["sample_step"])
    return dict(
        mode=mode,
        points=points,
        entry=points[0],
        exit=points[-1],
        straight_length=straight,
        turn_angle=angle,
        length=length,
        time=length / planning["coverage_speed"],
    )
