"""Fixed-K acyclic flow graph with expected-time edge weights."""
from dataclasses import dataclass
import math

from .round_costs import subsets


@dataclass(frozen=True)
class Edge:
    source: tuple
    target: tuple
    selected: int
    meeting: str
    duration: float
    weight: float


def build_graph(problem, costs, k, max_edges):
    full = costs.full
    source, sink = (0, full, 'initial'), (k, 0, 'terminal')
    states, edges, frontier = [source], [], [source]
    for layer in range(k):
        next_layer = set()
        for state in sorted(frontier):
            _, remaining, start = state
            survival = max(0., 1. - problem.detection_probability * sum(
                probability for i, probability in enumerate(problem.probabilities) if not remaining & (1 << i)))
            candidates = [remaining] if layer == k - 1 else subsets(remaining)
            for selected in candidates:
                left = remaining ^ selected
                if not selected or bin(left).count('1') < k - layer - 1:
                    continue
                for end in problem.meetings:
                    if len(edges) >= max_edges:
                        raise ValueError('exact graph exceeds max_edges; reduce region/candidate count or raise the explicit limit')
                    duration = costs.get(start, end, selected)[0] + problem.report_s
                    target = sink if layer == k - 1 else (layer + 1, left, end)
                    edges.append(Edge(state, target, selected, end, duration, survival * duration))
                    next_layer.add(target)
        frontier = sorted(next_layer)
        states.extend(frontier)
    return source, sink, states, edges


def shortest_path(source, sink, states, edges):
    outgoing = {s: [] for s in states}
    for index, edge in enumerate(edges):
        outgoing[edge.source].append((index, edge))
    distance, previous = {source: 0.}, {}
    for state in states:
        for index, edge in outgoing[state]:
            candidate = distance.get(state, math.inf) + edge.weight
            if candidate < distance.get(edge.target, math.inf):
                distance[edge.target] = candidate
                previous[edge.target] = index
    if sink not in previous:
        raise ValueError('no feasible complete allocation')
    route, state = [], sink
    while state != source:
        index = previous[state]
        route.append(index)
        state = edges[index].source
    return list(reversed(route)), distance[sink]


def gurobi_path(source, sink, states, edges, time_limit_s):
    try:
        import gurobipy as gp
    except ImportError as error:
        raise RuntimeError('Gurobi backend requires gurobipy and a working license; install them or explicitly set exact.backend: dag') from error
    try:
        with gp.Env(empty=True) as env:
            env.setParam('OutputFlag', 0)
            env.start()
            with gp.Model('round_search', env=env) as model:
                model.Params.TimeLimit = time_limit_s
                model.Params.MIPGap = 0.
                model.Params.Threads = 1
                x = model.addVars(len(edges), vtype=gp.GRB.BINARY, name='edge')
                outgoing, incoming = {s: [] for s in states}, {s: [] for s in states}
                for i, edge in enumerate(edges):
                    outgoing[edge.source].append(i)
                    incoming[edge.target].append(i)
                model.setObjective(gp.quicksum(edge.weight * x[i] for i, edge in enumerate(edges)), gp.GRB.MINIMIZE)
                for state in states:
                    rhs = 1 if state == source else -1 if state == sink else 0
                    model.addConstr(gp.quicksum(x[i] for i in outgoing[state]) - gp.quicksum(x[i] for i in incoming[state]) == rhs)
                model.optimize()
                if model.Status != gp.GRB.OPTIMAL:
                    raise RuntimeError('Gurobi did not certify optimality (status=%s); no task will be dispatched' % model.Status)
                chosen = {edge.source: i for i, edge in enumerate(edges) if x[i].X > .5}
                route, state = [], source
                while state != sink:
                    index = chosen[state]
                    route.append(index)
                    state = edges[index].target
                return route, model.ObjVal
    except gp.GurobiError as error:
        raise RuntimeError('Gurobi failed: %s; no automatic backend substitution' % error) from error
