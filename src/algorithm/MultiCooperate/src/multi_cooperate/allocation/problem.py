"""ROS-independent allocation contract; distances have already become seconds."""
from dataclasses import asdict, dataclass
import math


@dataclass
class AllocationProblem:
    scene_id: str
    robots: tuple
    regions: tuple
    probabilities: tuple
    nodes: tuple                 # (region_id, mode); independent of grid coordinates
    coverage: tuple
    meetings: tuple              # string form of shared rendezvous IDs
    detection_probability: float
    report_s: float
    starts: dict                 # location -> robot -> node
    ends: dict                   # meeting -> robot -> node
    transfers: list             # exit node -> entry node
    empty: dict                  # location -> meeting -> robot

    def validate(self):
        def numbers(values, count):
            if len(values) != count or any(type(v) not in (int, float) or not math.isfinite(v) or v < 0 for v in values):
                raise ValueError('invalid allocation costs or probabilities')
        if not self.robots or len(set(self.robots)) != len(self.robots):
            raise ValueError('unique robots required')
        if not self.regions or len(set(self.regions)) != len(self.regions):
            raise ValueError('unique regions required')
        if not self.meetings or len(set(self.meetings)) != len(self.meetings) or 'initial' in self.meetings:
            raise ValueError('unique rendezvous IDs required')
        if any(not g.isdigit() or int(g) < 1 for g in self.meetings):
            raise ValueError('positive rendezvous IDs required')
        numbers(self.probabilities, len(self.regions))
        numbers([self.detection_probability, self.report_s], 2)
        if sum(self.probabilities) > 1 + 1e-10 or self.detection_probability > 1:
            raise ValueError('probability exceeds one')
        if (len(set(self.nodes)) != len(self.nodes) or
                {j for j, m in self.nodes} != set(self.regions) or
                any(type(m) is not int or m not in (1, 2, 3, 4) for j, m in self.nodes)):
            raise ValueError('invalid coverage nodes')
        n, robots = len(self.nodes), len(self.robots)
        numbers(self.coverage, n)
        def matrix(rows, height, width):
            if len(rows) != height:
                raise ValueError('invalid allocation matrix size')
            for row in rows:
                numbers(row, width)
        matrix(self.transfers, n, n)
        locations = {'initial', *self.meetings}
        if set(self.starts) != locations or set(self.empty) != locations or set(self.ends) != set(self.meetings):
            raise ValueError('allocation locations disagree')
        for p in locations:
            matrix(self.starts[p], robots, n)
            if set(self.empty[p]) != set(self.meetings):
                raise ValueError('missing empty-task transfer')
            for g in self.meetings:
                numbers(self.empty[p][g], robots)
        for g in self.meetings:
            matrix(self.ends[g], robots, n)
        return self

    def to_dict(self):
        return asdict(self)

    @classmethod
    def from_dict(cls, value):
        value = dict(value)
        for key in ('robots', 'regions', 'probabilities', 'coverage', 'meetings'):
            value[key] = tuple(value[key])
        value['nodes'] = tuple(tuple(node) for node in value['nodes'])
        return cls(**value).validate()
