"""Eight-neighbour A* with exact endpoint connectors and optional edge collision tests."""

import heapq
import math

from multi_cooperate.regions.geometry import check_bounds, inside, number


def astar(start, goal, bounds, resolution, blocked=(), edge_clear=None):
    check_bounds(bounds)
    if not number(resolution) or resolution <= 0:
        raise ValueError("positive grid resolution required")
    for point in (start, goal):
        if len(point) != 2 or not all(map(number, point)) or not inside(point, bounds):
            raise ValueError("endpoint outside grid")
    xmin, xmax, ymin, ymax = bounds
    nx = math.ceil((xmax - xmin) / resolution)
    ny = math.ceil((ymax - ymin) / resolution)
    sx, sy = (xmax - xmin) / nx, (ymax - ymin) / ny
    blocked = set(blocked)
    source, dest = (-1, -1), (-2, -2)

    def cell(p):
        return round((p[0] - xmin) / sx), round((p[1] - ymin) / sy)

    def position(node):
        if node == source:
            return start
        if node == dest:
            return goal
        return min(xmax, xmin + sx * node[0]), min(ymax, ymin + sy * node[1])

    def nearby(node):
        x, y = node
        for i in range(max(0, x - 1), min(nx, x + 1) + 1):
            for j in range(max(0, y - 1), min(ny, y + 1) + 1):
                if (i, j) not in blocked:
                    yield i, j

    def clear(a, b):
        return edge_clear is None or edge_clear(a, b)

    def links(p):
        center = cell(p)
        # A blocked-cell mask describes discrete grid cells. Keep the exact
        # endpoint within its own cell until it reaches the center.
        candidates = [center] if blocked else nearby(center)
        return {node for node in candidates if clear(p, position(node))}

    if cell(start) in blocked or cell(goal) in blocked:
        raise ValueError("endpoint is blocked")
    if list(start) == list(goal):
        return [list(start)]
    if cell(start) == cell(goal) and clear(start, goal):
        return [list(start), list(goal)]
    if (
        not blocked
        and clear(start, goal)
        and (
            edge_clear is not None
            or max(abs(i - j) for i, j in zip(cell(start), cell(goal))) <= 1
        )
    ):
        return [list(start), list(goal)]

    start_links, goal_links = links(start), links(goal)

    def neighbors(node):
        if node == source:
            yield from sorted(start_links)
            return
        if node in goal_links:
            yield dest
        for nxt in nearby(node):
            if nxt == node:
                continue
            if (node[0], nxt[1]) in blocked or (nxt[0], node[1]) in blocked:
                continue
            if clear(position(node), position(nxt)):
                yield nxt

    queue = [(math.dist(start, goal), 0, source)]
    cost, parent = {source: 0}, {}
    while queue:
        _, g, cur = heapq.heappop(queue)
        if cur == dest:
            break
        if g != cost[cur]:
            continue
        for nxt in neighbors(cur):
            p = position(nxt)
            new = g + math.dist(position(cur), p)
            if new < cost.get(nxt, math.inf):
                cost[nxt], parent[nxt] = new, cur
                heapq.heappush(queue, (new + math.dist(p, goal), new, nxt))
    else:
        raise ValueError("no transit path on grid at the configured resolution")
    nodes = [dest]
    while nodes[-1] != source:
        nodes.append(parent[nodes[-1]])
    points = []
    for node in reversed(nodes):
        point = list(position(node))
        if not points or point != points[-1]:
            points.append(point)
    return points
