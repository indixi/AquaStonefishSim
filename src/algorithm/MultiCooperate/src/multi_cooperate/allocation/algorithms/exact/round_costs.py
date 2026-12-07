"""Held-Karp routes followed by labeled-robot minimax subset partitioning."""
from functools import lru_cache
import math


def subsets(mask):
    value = mask
    while True:
        yield value
        if value == 0:
            return
        value = (value - 1) & mask


class RoundCosts:
    def __init__(self, problem):
        self.p = problem
        self.bits = [1 << problem.regions.index(j) for j, mode in problem.nodes]
        self.full = (1 << len(problem.regions)) - 1
        # Instance-local caches avoid retaining previous experiment tables globally.
        self.routes = lru_cache(None)(self.routes)
        self.single = lru_cache(None)(self.single)
        self.partition = lru_cache(None)(self.partition)

    def routes(self, start, robot):
        p = self.p
        table = {}
        for mask in range(1, self.full + 1):
            for last, bit in enumerate(self.bits):
                if not mask & bit:
                    continue
                previous = mask ^ bit
                if not previous:
                    table[mask, last] = (p.starts[start][robot][last] + p.coverage[last], (last,))
                else:
                    options = ((table[previous, v][0] + p.transfers[v][last] + p.coverage[last],
                                table[previous, v][1] + (last,))
                               for v, b in enumerate(self.bits) if previous & b)
                    table[mask, last] = min(options)
        return table

    def single(self, start, end, robot, mask):
        if not mask:
            return self.p.empty[start][end][robot], ()
        table = self.routes(start, robot)
        return min((table[mask, u][0] + self.p.ends[end][robot][u], table[mask, u][1])
                   for u, bit in enumerate(self.bits) if mask & bit)

    def partition(self, start, end, robot_count, mask):
        if robot_count == 1:
            cost, route = self.single(start, end, 0, mask)
            return cost, (route,)
        best = (math.inf, ())
        for own in subsets(mask):
            cost, route = self.single(start, end, robot_count - 1, own)
            other_cost, routes = self.partition(start, end, robot_count - 1, mask ^ own)
            candidate = max(cost, other_cost), routes + (route,)
            if candidate < best:
                best = candidate
        return best

    def get(self, start, end, mask):
        return self.partition(start, end, len(self.p.robots), mask)
