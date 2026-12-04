import math
import unittest
from pathlib import Path

import yaml

from multi_cooperate.interfaces import generate_scene, plan_robot
from multi_cooperate.planning.transit import route_transit
from multi_cooperate.regions.geometry import point_in_region

BOUNDS = [0, 6, 0, 6]


def rectangle(x0, x1, y0, y1, rid=1):
    return dict(id=rid, vertices=[[x0, y0], [x1, y0], [x1, y1], [x0, y1]])


def hits_rect(a, b, rect):
    # Slab intersection independent of the planner's convex clipping implementation.
    lo, hi = 0, 1
    for i in (0, 1):
        coords = [p[i] for p in rect["vertices"]]
        delta = b[i] - a[i]
        if delta == 0:
            if not min(coords) <= a[i] <= max(coords):
                return False
        else:
            v, w = sorted(((min(coords) - a[i]) / delta, (max(coords) - a[i]) / delta))
            lo, hi = max(lo, v), min(hi, w)
    return lo <= hi


def length(points):
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


def hits_polygon(a, b, poly):
    # Independent separating-axis oracle: the normals of both the segment
    # and the convex polygon suffice to separate these two closed convex sets.
    for p, q in [(a, b)] + list(zip(poly, poly[1:] + poly[:1])):
        nx, ny = p[1] - q[1], q[0] - p[0]
        region = [nx * x + ny * y for x, y in poly]
        line = [nx * x + ny * y for x, y in (a, b)]
        if max(line) < min(region) or max(region) < min(line):
            return False
    return True


class TransitTests(unittest.TestCase):
    def test_open_direct(self):
        self.assertEqual(
            route_transit([0.3, 0.5], [4.8, 5.1], [], BOUNDS, 0.25),
            [[0.3, 0.5], [4.8, 5.1]],
        )

    def test_obstacles_and_shortcuts(self):
        for region in [rectangle(2, 4, 2, 4), rectangle(2.45, 2.47, 1, 4.99)]:
            args = ([0.1, 3.1], [5.9, 3.1], [region], BOUNDS, 1)
            raw = route_transit(*args, smooth=False)
            path = route_transit(*args)
            self.assertLessEqual(length(path), length(raw) + 1e-10)
            self.assertLess(len(path), len(raw))
            for points in (raw, path):
                self.assertFalse(
                    any(hits_rect(a, b, region) for a, b in zip(points, points[1:]))
                )
            with self.assertRaisesRegex(ValueError, "no transit path"):
                route_transit(
                    args[0], args[1], [rectangle(2.45, 2.47, 0, 6)], BOUNDS, 1
                )

    def test_internal_access(self):
        a, b, c = (
            rectangle(0.5, 1.5, 2, 4),
            rectangle(4.5, 5.5, 2, 4, 2),
            rectangle(2.9, 3.1, 1, 5, 3),
        )
        path = route_transit([1.49, 3], [4.51, 3], [a, b, c], BOUNDS, 0.25)
        self.assertEqual((path[0], path[-1]), ([1.49, 3], [4.51, 3]))
        self.assertLess(math.dist(path[0], path[1]), 0.011)
        self.assertLess(math.dist(path[-2], path[-1]), 0.011)
        for i, (p, q) in enumerate(zip(path, path[1:])):
            self.assertFalse(hits_rect(p, q, c))
            if i != 0:
                self.assertFalse(hits_rect(p, q, a))
            if i != len(path) - 2:
                self.assertFalse(hits_rect(p, q, b))

    def test_default_robot_times(self):
        config = Path(__file__).resolve().parents[1] / "config"

        def read(name):
            return yaml.safe_load(
                (config / (name + ".yaml")).read_text(encoding="utf8")
            )

        scene = generate_scene(
            *[read(k) for k in ("scene", "robots", "rendezvous", "planning")]
        )
        for name, decision in read("preview_decisions").items():
            result = plan_robot(scene, name, decision)
            for segment in result["transit"]:
                points = segment["points"]
                for i, (a, b) in enumerate(zip(points, points[1:])):
                    for region in scene["regions"]:
                        poly = region["vertices"]
                        if i == 0 and point_in_region(a, poly):
                            continue
                        if i == len(points) - 2 and point_in_region(b, poly):
                            continue
                        self.assertFalse(hits_polygon(a, b, poly))
                self.assertAlmostEqual(segment["length"], length(segment["points"]))
                self.assertAlmostEqual(
                    segment["time"],
                    length(segment["points"]) / scene["planning"]["transit_speed"],
                )
