"""Fixed assignments and a collective rendezvous reporting barrier."""

from copy import deepcopy

from multi_cooperate.scene.storage import validate_scene


def validate_mission(scene, config):
    validate_scene(scene)
    names = {r["name"] for r in scene["robots"]}
    region_ids = {r["id"] for r in scene["regions"]}
    docks = {d["id"] for d in scene["rendezvous"]}
    if len(names) != 3:
        raise ValueError("fixed mission requires three robot names")
    if (
        not isinstance(config, dict)
        or not isinstance(config.get("rounds"), list)
        or not config["rounds"]
    ):
        raise ValueError("nonempty rounds list required")
    visited = set()
    previous = None
    for row in config["rounds"]:
        if (
            not isinstance(row, dict)
            or type(row.get("id")) is not int
            or row["id"] < 1
            or (previous is not None and row["id"] <= previous)
        ):
            raise ValueError("round IDs must be positive, strictly increasing integers")
        previous = row["id"]
        assignments = row.get("assignments")
        if (
            row.get("rendezvous_id") not in docks
            or not isinstance(assignments, dict)
            or set(assignments) != names
        ):
            raise ValueError(
                "round requires a known rendezvous and an assignment for every robot"
            )
        if not any(assignments.values()):
            raise ValueError("each round must search at least one region")
        for visits in assignments.values():
            if not isinstance(visits, list):
                raise ValueError("visits must be a list")
            for v in visits:
                if (
                    not isinstance(v, dict)
                    or type(v.get("mode")) is not int
                    or v["mode"] not in (1, 2, 3, 4)
                ):
                    raise ValueError("visit requires mode 1 through 4")
                rid = v.get("region_id")
                if type(rid) is not int or rid not in region_ids or rid in visited:
                    raise ValueError("unknown or repeated assigned region")
                visited.add(rid)
    if visited != region_ids:
        raise ValueError("all regions must be assigned once")


class RoundCoordinator:
    def __init__(self, scene, config):
        validate_mission(scene, config)
        self._rounds = deepcopy(config["rounds"])
        self._index = 0
        self._reports = {}
        self.finished = False
        self.found = False

    @property
    def round_id(self):
        return self._rounds[self._index]["id"]

    def decisions(self):
        if self.finished:
            return {}
        row = self._rounds[self._index]
        return {
            name: dict(
                round_id=row["id"],
                rendezvous_id=row["rendezvous_id"],
                visits=deepcopy(visits),
            )
            for name, visits in row["assignments"].items()
        }

    def report(self, name, round_id, found):
        """The caller submits a robot's cached result only after confirmed docking."""
        row = self._rounds[self._index]
        if (
            name not in row["assignments"]
            or type(round_id) is not int
            or round_id != self.round_id
            or type(found) is not bool
        ):
            raise ValueError("invalid docked report for current round")
        if name in self._reports:
            if self._reports[name] != found:
                raise ValueError("conflicting duplicate docked report")
            return
        self._reports[name] = found
        if len(self._reports) < len(row["assignments"]):
            return
        self.found = any(self._reports.values())
        self.finished = self.found or self._index + 1 == len(self._rounds)
        if not self.finished:
            self._index += 1
            self._reports.clear()
