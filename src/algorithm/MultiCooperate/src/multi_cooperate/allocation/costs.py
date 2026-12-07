"""Shared nominal costs using exactly the robot-local planning primitives."""
import math

from multi_cooperate.planning.coverage import plan_coverage
from multi_cooperate.planning.transit import route_transit


class SceneCosts:
    def __init__(self, scene):
        self.scene = scene
        self.paths = {}
        self.coverage = {}

    def mode(self, region, mode):
        key = region['id'], mode
        if key not in self.coverage:
            self.coverage[key] = plan_coverage(region['vertices'], mode, self.scene['planning'], self.scene['bounds'])
        return self.coverage[key]

    def transfer(self, start, end):
        # Directed cache: A* tie-breaking/smoothing need not be symmetric.
        key = tuple(start[:2]), tuple(end[:2])
        if key not in self.paths:
            params = self.scene['planning']
            points = route_transit(key[0], key[1], self.scene['regions'], self.scene['bounds'], params['resolution'])
            self.paths[key] = sum(math.dist(a, b) for a, b in zip(points, points[1:])) / params['transit_speed']
        return self.paths[key]
