import copy
import unittest

from test_core import CONFIG, PLAN
from multi_cooperate.interfaces import generate_scene
from multi_cooperate.allocation.fixed import RoundCoordinator, validate_mission

NAMES = ["leader", "follower_1", "follower_2"]


def fixture():
    robots = [
        dict(
            name=n,
            role="leader" if i == 0 else "follower",
            pose=[-6, -2 + 2 * i, 3.3, 0],
        )
        for i, n in enumerate(NAMES)
    ]
    dock = dict(id=1, poses={r["name"]: list(r["pose"]) for r in robots})
    scene = generate_scene(CONFIG, robots, [dock], PLAN)
    config = {
        "rounds": [
            dict(
                id=i + 1,
                rendezvous_id=1,
                assignments={
                    n: [dict(region_id=3 * i + j + 1, mode=j + 1)]
                    for j, n in enumerate(NAMES)
                },
            )
            for i in range(2)
        ]
    }
    return scene, config


class AllocationTests(unittest.TestCase):
    def test_entirely_empty_round_is_rejected(self):
        scene, mission = fixture()
        mission['rounds'].insert(0, dict(id=0, rendezvous_id=1, assignments={n: [] for n in NAMES}))
        for index, row in enumerate(mission['rounds'], 1):
            row['id'] = index
        with self.assertRaisesRegex(ValueError, 'at least one region'):
            validate_mission(scene, mission)

    def test_barrier(self):
        scene, config = fixture()
        c = RoundCoordinator(scene, config)
        first = c.decisions()
        self.assertEqual(set(first), set(NAMES))
        for name in NAMES[:-1]:
            c.report(name, 1, False)
            self.assertEqual(c.decisions(), first)
        c.report(NAMES[-1], 1, False)
        self.assertEqual(c.round_id, 2)
        for n in NAMES:
            c.report(n, 2, False)
        self.assertTrue(c.finished)
        self.assertFalse(c.found)

    def test_positive_only_on_collective_arrival(self):
        s, cfg = fixture()
        c = RoundCoordinator(s, cfg)
        c.report(NAMES[0], 1, True)
        self.assertFalse(c.finished)
        self.assertFalse(c.found)
        c.report(NAMES[0], 1, True)
        for n in NAMES[1:]:
            c.report(n, 1, False)
        self.assertTrue(c.finished and c.found)
        self.assertEqual(c.round_id, 1)

    def test_validation_and_empty_visits(self):
        s, c = fixture()
        a = c["rounds"][0]["assignments"]
        a[NAMES[0]].extend(a[NAMES[1]])
        a[NAMES[1]] = []
        validate_mission(s, c)
        for bad in ("duplicate", "missing", "mode", "robot", "round"):
            cfg = copy.deepcopy(c)
            r = cfg["rounds"][0]
            if bad == "duplicate":
                r["assignments"][NAMES[0]].append(dict(region_id=1, mode=1))
            elif bad == "missing":
                r["assignments"][NAMES[0]].pop()
            elif bad == "mode":
                r["assignments"][NAMES[0]][0]["mode"] = 9
            elif bad == "robot":
                del r["assignments"][NAMES[1]]
            else:
                r["id"] = 2
            with self.assertRaises(ValueError):
                validate_mission(s, cfg)
