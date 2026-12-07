"""Compare K=1..M on the same graph model; return the existing mission schema."""
import math
import time

from .round_costs import RoundCosts
from .state_graph import build_graph, gurobi_path, shortest_path


def solve(problem, options, progress=None):
    problem.validate()
    options = dict(options)
    if set(options) - {'backend', 'rounds', 'max_regions', 'max_edges', 'time_limit_s'}:
        raise ValueError('unknown exact solver option')
    backend = options.get('backend', 'gurobi')
    if backend not in ('gurobi', 'dag'):
        raise ValueError('exact backend must be gurobi or dag')
    m = len(problem.regions)
    max_regions, max_edges = options.get('max_regions', 10), options.get('max_edges', 2000000)
    if any(type(v) is not int or v < 1 for v in (max_regions, max_edges)) or m > max_regions or m > 31:
        raise ValueError('invalid limits or region count exceeds exact/round encoding limit')
    limit = options.get('time_limit_s', 120.)
    if type(limit) not in (int, float) or not math.isfinite(limit) or limit <= 0:
        raise ValueError('positive finite time_limit_s required')
    requested = options.get('rounds', 'all')
    if requested == 'all':
        counts = list(range(1, m + 1))
    elif type(requested) is int and 1 <= requested <= m:
        counts = [requested]
    else:
        raise ValueError('rounds must be all or an integer in 1..region_count')
    begun = time.monotonic()
    costs, candidates, comparison = RoundCosts(problem), [], []
    for k in counts:
        if progress:
            progress('building round graph K=%d/%d' % (k, m))
        source, sink, states, edges = build_graph(problem, costs, k, max_edges)
        if progress:
            progress('solving K=%d backend=%s states=%d edges=%d' % (k, backend, len(states), len(edges)))
        started = time.monotonic()
        if backend == 'gurobi':
            route, objective = gurobi_path(source, sink, states, edges, limit)
        else:
            route, objective = shortest_path(source, sink, states, edges)
        solver_s = time.monotonic() - started
        rounds, timing, elapsed, checked = [], [], 0., 0.
        for round_id, index in enumerate(route, 1):
            edge = edges[index]
            _, paths = costs.get(edge.source[2], edge.meeting, edge.selected)
            assignments, arrivals = {}, []
            for robot, path in enumerate(paths):
                assignments[problem.robots[robot]] = [dict(region_id=problem.nodes[n][0], mode=problem.nodes[n][1]) for n in path]
                if path:
                    t = problem.starts[edge.source[2]][robot][path[0]] + problem.ends[edge.meeting][robot][path[-1]]
                    t += sum(problem.coverage[n] for n in path)
                    t += sum(problem.transfers[a][b] for a, b in zip(path, path[1:]))
                else:
                    t = problem.empty[edge.source[2]][edge.meeting][robot]
                arrivals.append(t)
            duration = max(arrivals) + problem.report_s
            if not math.isclose(duration, edge.duration, rel_tol=1e-9, abs_tol=1e-8):
                raise RuntimeError('restored route disagrees with round cost')
            rounds.append(dict(id=round_id, rendezvous_id=int(edge.meeting), assignments=assignments))
            timing.append(dict(round_id=round_id, start_s=elapsed, duration_s=duration,
                               report_end_s=elapsed + duration,
                               arrivals_s=dict(zip(problem.robots, arrivals)),
                               waits_s=dict(zip(problem.robots, (max(arrivals)-a for a in arrivals)))))
            elapsed += duration
            checked += edge.weight
        if not math.isclose(objective, checked, rel_tol=1e-8, abs_tol=1e-7):
            raise RuntimeError('restored objective disagrees with solver')
        comparison.append(dict(K=k, objective_s=checked, solver_s=solver_s, edges=len(edges), optimal=True))
        if progress:
            progress('solved K=%d expected_report_s=%.3f' % (k, checked))
        candidates.append(dict(mission={'rounds': rounds}, objective_s=checked, round_timing=timing))
    best = min(candidates, key=lambda r: (r['objective_s'], len(r['mission']['rounds'])))
    return dict(best, method='exact', backend=backend, best_K=len(best['mission']['rounds']),
                global_optimality_certified=counts == list(range(1, m+1)), comparison=comparison,
                elapsed_s=time.monotonic()-begun)
