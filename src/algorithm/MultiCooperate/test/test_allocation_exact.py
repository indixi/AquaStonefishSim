"""Compare subset/round optimization with independent exhaustive enumeration."""
import itertools
import math
import os
import unittest

from multi_cooperate.allocation.problem import AllocationProblem
from multi_cooperate.allocation.algorithms.exact.solver import solve


def tiny_problem():
    # Deliberately different per-robot berths and two rendezvous candidates.
    nodes = ((1, 1), (1, 2), (2, 1), (2, 2), (3, 1), (3, 2))
    entries = (1., 2., 4., 5., 8., 9.)
    exits = (2., 1., 5., 4., 9., 8.)
    poses = {'initial': (0., 6., 10.), '1': (0., 1., 2.), '2': (7., 8., 10.)}
    return AllocationProblem(
        scene_id='tiny', robots=('leader', 'follower_1', 'follower_2'),
        regions=(1, 2, 3), probabilities=(.7, .2, .1), nodes=nodes,
        coverage=(2.,) * 6, meetings=('1', '2'), detection_probability=1., report_s=1.,
        starts={p: [[abs(x-y) for y in entries] for x in xs] for p, xs in poses.items()},
        ends={g: [[abs(x-y) for x in exits] for y in poses[g]] for g in ('1', '2')},
        transfers=[[abs(x-y) for y in entries] for x in exits],
        empty={p: {g: [abs(x-y) for x, y in zip(xs, poses[g])] for g in ('1', '2')}
               for p, xs in poses.items()})


def brute_round(p, start, selected, end):
    best = math.inf
    for owners in itertools.product(range(3), repeat=len(selected)):
        arrivals = []
        for robot in range(3):
            ids = [j for j, owner in zip(selected, owners) if owner == robot]
            cost = p.empty[start][end][robot] if not ids else math.inf
            for order in itertools.permutations(ids) if ids else []:
                for modes in itertools.product((1, 2), repeat=len(ids)):
                    route = [p.nodes.index((j, m)) for j, m in zip(order, modes)]
                    t = p.starts[start][robot][route[0]] + p.ends[end][robot][route[-1]]
                    t += sum(p.coverage[n] for n in route)
                    t += sum(p.transfers[a][b] for a, b in zip(route, route[1:]))
                    cost = min(cost, t)
            arrivals.append(cost)
        best = min(best, max(arrivals) + p.report_s)
    return best


def brute_all(p, k):
    best = math.inf
    for slots in itertools.product(range(k), repeat=len(p.regions)):
        if set(slots) != set(range(k)):
            continue
        for meetings in itertools.product(p.meetings, repeat=k):
            cost, survival, start = 0., 1., 'initial'
            for slot, end in enumerate(meetings):
                ids = [j for j, s in zip(p.regions, slots) if s == slot]
                cost += survival * brute_round(p, start, ids, end)
                survival -= sum(p.probabilities[p.regions.index(j)] * p.detection_probability for j in ids)
                start = end
            best = min(best, cost)
    return best


class ExactTests(unittest.TestCase):
    @unittest.skipUnless(os.environ.get('MC_TEST_GUROBI') == '1', 'set MC_TEST_GUROBI=1 with Gurobi installed/licensed')
    def test_gurobi_matches_independent_enumeration(self):
        p = tiny_problem()
        result = solve(p, {'backend': 'gurobi', 'rounds': 'all'})
        for row in result['comparison']:
            self.assertAlmostEqual(row['objective_s'], brute_all(p, row['K']))

    def test_all_round_counts_match_independent_enumeration(self):
        p = tiny_problem()
        result = solve(p, {'backend': 'dag', 'rounds': 'all'})
        for row in result['comparison']:
            self.assertAlmostEqual(row['objective_s'], brute_all(p, row['K']))
        self.assertAlmostEqual(result['objective_s'], min(r['objective_s'] for r in result['comparison']))
        self.assertTrue(result['global_optimality_certified'])
        from multi_cooperate.allocation.algorithms.fixed import solve as evaluate
        self.assertAlmostEqual(evaluate(p, result['mission'])['objective_s'], result['objective_s'])
        visits = [v['region_id'] for r in result['mission']['rounds'] for vs in r['assignments'].values() for v in vs]
        self.assertEqual(sorted(visits), list(p.regions))

    def test_detection_probability_and_report_cost_affect_objective(self):
        p = tiny_problem()
        p.detection_probability = .4
        p.report_s = 12.
        result = solve(p, {'backend': 'dag', 'rounds': 'all'})
        self.assertAlmostEqual(result['objective_s'], min(brute_all(p, k) for k in (1, 2, 3)))

    def test_fixed_k_does_not_claim_global_optimality(self):
        result = solve(tiny_problem(), {'backend': 'dag', 'rounds': 2})
        self.assertEqual(len(result['mission']['rounds']), 2)
        self.assertFalse(result['global_optimality_certified'])

    def test_empty_robot_still_pays_travel_to_its_berth(self):
        p = tiny_problem()
        p.empty['initial']['1'] = [200., 300., 400.]
        result = solve(p, {'backend': 'dag', 'rounds': 1})
        self.assertAlmostEqual(result['objective_s'], brute_all(p, 1))

    def test_guard_limits_and_unknown_backend_fail_explicitly(self):
        for config in ({'max_regions': 2}, {'max_edges': 1}, {'backend': 'unknown'}, {'rounds': 0}):
            with self.assertRaises(ValueError):
                solve(tiny_problem(), dict({'backend': 'dag'}, **config))


if __name__ == '__main__':
    unittest.main()
