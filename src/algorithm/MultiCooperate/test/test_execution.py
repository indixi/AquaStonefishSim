import math
import random
import unittest
from pathlib import Path

import yaml

from test_allocation import fixture, NAMES
from multi_cooperate.execution.follower import RouteExecutor
from multi_cooperate.execution.avoidance import safe_velocity
from multi_cooperate.execution.follower import DEFAULTS
from multi_cooperate.interfaces import generate_scene
from multi_cooperate.allocation.fixed import RoundCoordinator
from multi_cooperate.planning.transit import ConvexObstacle


class ExecutionTests(unittest.TestCase):
    def test_boundary_entry_with_millimeter_tracking_noise(self):
        scene, _ = fixture()
        robot = scene["robots"][0]
        decision = dict(round_id=1, rendezvous_id=1,
                        visits=[dict(region_id=scene["regions"][0]["id"], mode=1)])
        for noise in (0.001, 0.003):
            with self.subTest(noise=noise):
                executor = RouteExecutor(scene, robot["name"], decision, robot["pose"], {})
                points = executor.sections[0][1]
                entry = points[-1]
                obstacle = ConvexObstacle(scene["regions"][0]["vertices"])
                normal = min(obstacle.faces, key=lambda f: abs(sum(
                    (entry[k] - f[0][k]) * f[2][k] for k in (0, 1))))[2]
                pose = [entry[k] + 0.15 * normal[k] for k in (0, 1)] + robot["pose"][2:]
                executor.point = len(points) - 2
                velocity = [0.0, 0.0]
                rng = random.Random(12)
                for _ in range(100):
                    measured = [pose[k] + rng.uniform(-noise, noise) for k in (0, 1)] + pose[2:]
                    result = executor.update(measured, velocity, [], 0.05)
                    if result["phase"] == "coverage":
                        break
                    # First-order velocity response rather than perfect tracking.
                    for k in (0, 1):
                        velocity[k] += 0.125 * (result["velocity"][k] - velocity[k])
                        pose[k] += 0.05 * velocity[k]
                    pose[3] += 0.05 * result["velocity"][3]
                self.assertEqual(result["phase"], "coverage")
                self.assertLessEqual(math.dist(measured[:2], entry), executor.cfg["waypoint_tolerance"])
                self.assertGreater(math.hypot(*result["velocity"][:2]), 0)

    def test_access_tolerance_is_local_to_endpoint_region(self):
        scene, _ = fixture()
        robot = scene["robots"][0]
        executor = RouteExecutor(scene, robot["name"], dict(visits=[], rendezvous_id=1), robot["pose"], {})
        executor.obstacles = [ConvexObstacle([[0, -1], [1, -1], [1, 1], [0, 1]])]
        entry_path = [[-1, 0], [-1e-8, 0], [0, 0]]
        self.assertTrue(executor._clear([-0.002, 0.002], [0, 0], entry_path, 2))
        self.assertFalse(executor._clear([-0.2, 0.2], [0, 0], entry_path, 2))
        # Ordinary transit edges must still avoid every region.
        self.assertFalse(executor._clear([-0.002, 0], [0.002, 0], [[-1, 0], [2, 0]], 1))
        # An adjacent non-target region cannot inherit the access exception.
        executor.obstacles.append(ConvexObstacle([[-0.0015, -0.01], [-0.0005, -0.01],
                                                  [-0.0005, 0.01], [-0.0015, 0.01]]))
        self.assertFalse(executor._clear([-0.002, 0], [0, 0], entry_path, 2))

    def test_boundary_exit_allows_small_tracking_error(self):
        scene, _ = fixture()
        robot = scene["robots"][0]
        executor = RouteExecutor(scene, robot["name"], dict(visits=[], rendezvous_id=1), robot["pose"], {})
        executor.obstacles = [ConvexObstacle([[0, -1], [1, -1], [1, 1], [0, 1]])]
        path = [[0, 0], [-1e-8, 0], [-1, 0]]
        self.assertTrue(executor._clear([0.002, 0.002], [-1e-8, 0], path, 1))
        self.assertFalse(executor._clear([0.2, 0.2], [-1e-8, 0], path, 1))

    def test_default_three_vehicle_mission(self):
        self._run_mission(False)

    def test_narrow_docking_corridor(self):
        self._run_mission(True)

    def _run_mission(self, narrow):
        root = Path(__file__).resolve().parents[1] / "config"

        def load(path):
            return yaml.safe_load((root / path).read_text(encoding="utf8"))

        args = [
            load("mission/" + k + ".yaml")
            for k in ("scene", "robots", "rendezvous", "planning")
        ]
        if narrow:
            for robot in args[1]:
                if robot["name"] != "leader":
                    y = -3.1 if robot["name"] == "follower_1" else -1.9
                    robot["pose"][1] = args[2][0]["poses"][robot["name"]][1] = y
        scene = generate_scene(*args)
        coord = RoundCoordinator(scene, load("mission.yaml"))
        cfg = load("execution.yaml")
        poses = {r["name"]: r["pose"][:] for r in scene["robots"]}
        velocities = {n: [0.0, 0.0] for n in poses}
        while not coord.finished:
            decisions = coord.decisions()
            executors = {
                n: RouteExecutor(scene, n, d, poses[n], cfg)
                for n, d in decisions.items()
            }
            completed = set()
            for step in range(2000):
                results = {}
                for n, e in executors.items():
                    neighbors = [
                        dict(name=o, position=poses[o][:2], velocity=velocities[o])
                        for o in poses
                        if o != n
                    ]
                    results[n] = e.update(poses[n], velocities[n], neighbors, 0.1)
                for n, result in results.items():
                    v = result["velocity"]
                    velocities[n] = v[:2]
                    poses[n] = [q + 0.1 * w for q, w in zip(poses[n], v)]
                    if result["arrived"] and n not in completed:
                        coord.report(n, decisions[n]["round_id"], False)
                        completed.add(n)
                for i, n in enumerate(NAMES):
                    for o in NAMES[:i]:
                        self.assertGreaterEqual(
                            math.dist(poses[n][:2], poses[o][:2]), 0.65 - 1e-7
                        )
                if len(completed) == 3:
                    break
            self.assertEqual(
                completed,
                set(poses),
                msg=str(
                    {
                        n: (e.section, e.point, poses[n], velocities[n])
                        for n, e in executors.items()
                    }
                ),
            )

    def test_invalid_parameters(self):
        s, _ = fixture()
        p = s["robots"][0]["pose"]
        for cfg in (
            {"robot_radius": -1},
            {"neighbor_range": 0.3},
            {"max_speed": float("nan")},
        ):
            with self.assertRaises(ValueError):
                RouteExecutor(s, NAMES[0], dict(visits=[], rendezvous_id=1), p, cfg)

    def test_actual_pose_and_closed_loop_route(self):
        s, cfg = fixture()
        name = NAMES[0]
        pose = [-6, -1.8, 2.9, 0.8]
        dec = dict(
            round_id=1, visits=cfg["rounds"][0]["assignments"][name], rendezvous_id=1
        )
        exe = RouteExecutor(s, name, dec, pose, {})
        self.assertEqual(exe.plan["transit"][0]["points"][0], pose[:2])
        actual = []
        xy = [0, 0]
        for _ in range(4500):
            cmd = exe.update(pose, xy, [], 0.05)
            v = cmd["velocity"]
            if cmd["phase"] == "coverage":
                actual.append(pose[:2])
            pose = [x + y * 0.05 for x, y in zip(pose, v)]
            xy = v[:2]
            if cmd["arrived"]:
                break
        self.assertTrue(cmd["arrived"])
        for pt in exe.plan["coverage"][0]["points"]:
            self.assertLess(min(math.dist(pt, q) for q in actual), 0.17)
        self.assertLess(math.dist(pose[:2], [-6, -2]), 0.13)
        self.assertLess(abs(pose[2] - 3.3), 0.1)
        self.assertLess(abs(math.atan2(math.sin(pose[3]), math.cos(pose[3]))), 0.13)

    def test_stationary_confirmation(self):
        s, _ = fixture()
        p = s["robots"][0]["pose"]
        e = RouteExecutor(s, NAMES[0], dict(visits=[], rendezvous_id=1), p, {})
        for i in range(10):
            self.assertFalse(e.update(p, [0.2, 0], [], 0.1)["arrived"])
        for i in range(5):
            out = e.update(p, [0, 0], [], 0.1)
        self.assertTrue(out["arrived"])
        self.assertEqual(out["phase"], "hold")
        self.assertFalse(
            e.update([p[0], p[1] + 0.5, p[2], p[3]], [0, 0], [], 0.1)["arrived"]
        )

    def test_dock_requires_measured_yaw_to_settle(self):
        scene, _ = fixture()
        pose = scene["robots"][0]["pose"]
        executor = RouteExecutor(
            scene, NAMES[0], dict(visits=[], rendezvous_id=1), pose, {}
        )
        for yaw in (-0.10, -0.05, 0, 0.05):
            out = executor.update([*pose[:3], yaw], [0, 0], [], 0.1)
            self.assertFalse(out["arrived"])
        for yaw in (0.05 + 2 * math.pi, 0.05, 0.05 + 2 * math.pi):
            out = executor.update([*pose[:3], yaw], [0, 0], [], 0.1)
        self.assertTrue(out["arrived"])

    def test_range_includes_next_step_closing_distance(self):
        cfg = dict(DEFAULTS, neighbor_range=0.66)
        poses = [[0, 0], [0.67, 0]]
        velocities = [[0.5, 0], [-0.5, 0]]
        steps = []
        for i in (0, 1):
            j = 1 - i
            n = dict(name=str(j), position=poses[j], velocity=velocities[j])
            v = safe_velocity(
                str(i),
                poses[i],
                velocities[i],
                velocities[i],
                [n],
                0.1,
                cfg,
                lambda w: True,
            )
            steps.append([x + 0.1 * w for x, w in zip(poses[i], v)])
        self.assertGreaterEqual(math.dist(*steps), 0.65)

        # The measured peer velocity can exceed the local command cap.
        n = dict(name="b", position=[0.81, 0], velocity=[-1.3, 0])
        v = safe_velocity(
            "a", poses[0], velocities[0], velocities[0], [n], 0.1, cfg, lambda w: True
        )
        self.assertGreaterEqual(
            math.dist([0.1 * v[0], 0.1 * v[1]], [0.81 - 0.13, 0]), 0.65
        )

    def test_encounters(self):
        for starts, ends in [
            ([[-2, 0], [2, 0]], [[2, 0], [-2, 0]]),
            ([[-2, 0], [0, -2]], [[2, 0], [0, 2]]),
        ]:
            p = [list(x) for x in starts]
            vel = [[0, 0], [0, 0]]
            closest = 10
            for _ in range(600):
                new = []
                for i in range(2):
                    j = 1 - i
                    dx, dy = ends[i][0] - p[i][0], ends[i][1] - p[i][1]
                    scale = min(1, 0.5 / max(0.001, math.hypot(dx, dy)))
                    neighbors = [dict(name=str(j), position=p[j], velocity=vel[j])]
                    new.append(
                        safe_velocity(
                            str(i),
                            p[i],
                            vel[i],
                            [dx * scale, dy * scale],
                            neighbors,
                            0.05,
                            DEFAULTS,
                            lambda v: True,
                        )
                    )
                vel = new
                p = [[x + v * 0.05 for x, v in zip(q, w)] for q, w in zip(p, vel)]
                closest = min(closest, math.dist(*p))
                if all(math.dist(a, b) < 0.12 for a, b in zip(p, ends)):
                    break
            self.assertGreaterEqual(closest, 0.65 - 1e-5)
            self.assertTrue(all(math.dist(a, b) < 0.12 for a, b in zip(p, ends)))

    def test_close_recovery(self):
        neighbors = [dict(name="b", position=[0.4, 0], velocity=[0, 0])]
        v = safe_velocity(
            "a", [0, 0], [0, 0], [0.5, 0], neighbors, 0.1, DEFAULTS, lambda w: True
        )
        self.assertLess(v[0], 0)
