"""Fixed baseline evaluated with the same costs and objective as other methods."""
from copy import deepcopy


def solve(problem, mission):
    start, survival, elapsed, objective = 'initial', 1., 0., 0.
    timing = []
    for row in mission['rounds']:
        end, arrivals = str(row['rendezvous_id']), {}
        for robot, name in enumerate(problem.robots):
            route = [problem.nodes.index((v['region_id'], v['mode'])) for v in row['assignments'][name]]
            if route:
                cost = problem.starts[start][robot][route[0]] + problem.ends[end][robot][route[-1]]
                cost += sum(problem.coverage[n] for n in route)
                cost += sum(problem.transfers[a][b] for a, b in zip(route, route[1:]))
            else:
                cost = problem.empty[start][end][robot]
            arrivals[name] = cost
        latest = max(arrivals.values())
        duration = latest + problem.report_s
        objective += max(0., survival) * duration
        timing.append(dict(round_id=row['id'], start_s=elapsed, duration_s=duration,
                           report_end_s=elapsed + duration, arrivals_s=arrivals,
                           waits_s={name: latest-t for name, t in arrivals.items()}))
        elapsed += duration
        for visits in row['assignments'].values():
            survival -= sum(problem.probabilities[problem.regions.index(v['region_id'])] * problem.detection_probability for v in visits)
        start = end
    return dict(mission=deepcopy(mission), objective_s=objective, round_timing=timing,
                method='fixed', backend='fixed', best_K=len(mission['rounds']),
                global_optimality_certified=False, comparison=[])
