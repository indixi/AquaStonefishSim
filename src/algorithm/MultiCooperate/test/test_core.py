import math
import unittest

from multi_cooperate.interfaces import (
    generate_scene,
    validate_scene,
    plan_robot,
    sample_trial,
)
from multi_cooperate.planning.astar import astar
from multi_cooperate.planning.coverage import plan_coverage, scanlines
from multi_cooperate.planning.turns import connect
from multi_cooperate.regions.geometry import point_in_region, separation

CONFIG = dict(
    bounds=[-7, 7, -4, 4],
    depth=3.3,
    seed=42,
    region_count=6,
    min_radius=0.6,
    max_radius=1.0,
    vertices=6,
    gap=0.2,
)
PLAN = dict(
    sw=0.6,
    overlap=0.2,
    coverage_speed=0.3,
    transit_speed=0.5,
    turn_radius=0.15,
    resolution=0.2,
    sample_step=0.05,
)
ROBOTS = [dict(name="a", role="leader", pose=[0, 0, 3.3, 0])]
DOCKS = [dict(id="dock", poses={"a": [0, 0, 3.3, 0]})]


def scene(**overrides):
    return generate_scene(dict(CONFIG, **overrides), ROBOTS, DOCKS, PLAN)


class CoreTests(unittest.TestCase):
    def test_band_count_and_outer_offsets(self):
        _, lines = scanlines([[0, 0], [3, 0], [3, 1.5], [0, 1.5]], PLAN)
        self.assertEqual(len(lines), 4)
        self.assertAlmostEqual(lines[0][0][1], 0.1875)
        self.assertAlmostEqual(lines[-1][0][1], 1.3125)

    def test_generation_parameters_round_trip(self):
        s = scene()
        self.assertEqual(s["generation"], CONFIG)
        self.assertEqual(generate_scene(s["generation"], s["robots"], s["rendezvous"], s["planning"]), s)
        s["generation"]["region_count"] += 1
        with self.assertRaises(ValueError):
            validate_scene(s)

    def test_scenes(self):
        for seed in range(12):
            s = scene(seed=seed)
            self.assertEqual(s, scene(seed=seed))
            regions = s["regions"]
            self.assertAlmostEqual(sum(r["probability"] for r in regions), 1)
            for i, r in enumerate(regions):
                self.assertTrue(
                    all(
                        separation(r["vertices"], q["vertices"]) >= 0.2 - 1e-8
                        for q in regions[:i]
                    )
                )
                self.assertTrue(point_in_region(r["vertices"][0], r["vertices"]))
            validate_scene(s)

    def test_invalid(self):
        for options in [
            dict(min_radius=-1),
            dict(bounds=[0, 0, 1, 2]),
            dict(vertices=2),
            dict(region_count=0),
        ]:
            with self.assertRaises(ValueError):
                scene(**options)
        with self.assertRaises(ValueError):
            plan_coverage([[0, 0], [2, 0], [1, 0.1], [2, 2], [0, 2]], 1, PLAN)
        s = scene()
        s["regions"][0]["probability"] += 0.1
        with self.assertRaises(ValueError):
            validate_scene(s)

    def test_triangle_modes(self):
        vertices = [[0, 0], [5, 0.3], [0.7, 2]]
        paths = [plan_coverage(vertices, mode, PLAN) for mode in range(1, 5)]
        self.assertEqual(len({tuple(p["entry"]) for p in paths}), 4)
        for p in paths:
            self.assertEqual(p["points"][0], p["entry"])
            self.assertEqual(p["points"][-1], p["exit"])
            self.assertAlmostEqual(
                p["length"], p["straight_length"] + p["arc_length"]
            )
            self.assertAlmostEqual(p["time"], p["length"] / 0.3)
            steps = [
                math.hypot(b[0] - a[0], b[1] - a[1])
                for a, b in zip(p["points"], p["points"][1:])
            ]
            self.assertAlmostEqual(sum(steps), p["length"], delta=0.015 * p["length"])
            for i in range(21):
                for j in range(21 - i):
                    x = (5 * i + 0.7 * j) / 20
                    y = (0.3 * i + 2 * j) / 20
                    self.assertLessEqual(
                        min(math.hypot(x - u, y - v) for u, v in p["points"]), 0.303
                    )

    def test_astar(self):
        bounds = [0, 3, 0, 3]
        self.assertEqual(astar([.49, .49], [.51, .51], bounds, 1), [[.49, .49], [.51, .51]])
        path = astar([0.13, 0.2], [2.87, 2.99], bounds, 1)
        self.assertEqual(path[0], [0.13, 0.2])
        self.assertEqual(path[-1], [2.87, 2.99])
        for start, blocked in [([-1, 0], []), ([0, 0], [(0, 1), (1, 0)])]:
            with self.assertRaises(ValueError):
                astar(start, [3, 3], bounds, 1, blocked)

    def test_tangent_continuity(self):
        for end in ((0.2, 0.1), (-0.1, 0.05), (1.0, 0.3), (0.1, -0.6)):
            curves = connect((0, 0), 0, end, math.pi, 0.15, None)
            last_point, last_heading = (0, 0), 0
            for kind, a, b, *rest in curves:
                self.assertLess(
                    math.hypot(a[0] - last_point[0], a[1] - last_point[1]), 1e-9
                )
                if kind == "line":
                    if math.hypot(a[0] - b[0], a[1] - b[1]) < 1e-10:
                        continue
                    h0 = h1 = math.atan2(b[1] - a[1], b[0] - a[0])
                else:
                    center, theta, sign, angle = rest
                    h0 = theta + sign * math.pi / 2
                    h1 = h0 + sign * angle
                    self.assertAlmostEqual(
                        math.hypot(b[0] - center[0], b[1] - center[1]), 0.15
                    )
                self.assertAlmostEqual(math.cos(last_heading - h0), 1)
                last_point, last_heading = b, h1
            self.assertAlmostEqual(math.cos(last_heading - math.pi), 1)
            self.assertEqual(last_point, end)

    def test_single_strip_and_impossible_turn(self):
        small = [[0, 0], [1, 0], [1, 0.2], [0, 0.2]]
        paths = [plan_coverage(small, m, PLAN) for m in range(1, 5)]
        self.assertEqual(paths[0]["points"], paths[2]["points"])
        self.assertEqual(paths[1]["points"], paths[3]["points"])
        self.assertEqual(paths[0]["turn_angle"], 0)
        self.assertAlmostEqual(paths[0]["length"], 1.0)
        self.assertFalse(paths[0]["boundary_pass"])
        plan_coverage([[0, 0], [2, 0], [2, 1], [0, 1]], 1, PLAN, [0, 2, 0, 1])

    def test_plans_trials(self):
        s = scene()
        d = dict(
            visits=[dict(region_id=s["regions"][0]["id"], mode=1)], rendezvous_id="dock"
        )
        p = plan_robot(s, "a", d)
        self.assertEqual(len(p["transit"]), 2)
        self.assertAlmostEqual(
            p["total_time"],
            sum(x["time"] for k in ("coverage", "transit") for x in p[k]),
        )
        counts = {}
        for seed in range(600):
            t = sample_trial(s, seed, "trial")
            key = t["target_region_id"]
            counts[key] = counts.get(key, 0) + 1
        for r in s["regions"]:
            self.assertAlmostEqual(
                counts.get(r["id"], 0) / 600, r["probability"], delta=0.07
            )
