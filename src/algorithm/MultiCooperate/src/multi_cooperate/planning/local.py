import math

from multi_cooperate.planning.transit import route_transit
from multi_cooperate.planning.coverage import plan_coverage
from multi_cooperate.scene.storage import validate_scene


def plan_robot(scene, name, decision):
    validate_scene(scene)
    robots = {r["name"]: r for r in scene["robots"]}
    docks = {d["id"]: d for d in scene["rendezvous"]}
    regions = {r["id"]: r for r in scene["regions"]}
    if (
        name not in robots
        or decision.get("rendezvous_id") not in docks
        or not isinstance(decision.get("visits"), list)
    ):
        raise ValueError("invalid robot or local decision")
    params = scene["planning"]
    coverage = []
    for visit in decision["visits"]:
        rid = visit["region_id"]
        if rid not in regions:
            raise ValueError("unknown region " + str(rid))
        segment = plan_coverage(
            regions[rid]["vertices"], visit["mode"], params, scene["bounds"]
        )
        coverage.append(dict(segment, region_id=rid))
    dock = docks[decision["rendezvous_id"]]["poses"][name][:2]
    starts = [robots[name]["pose"][:2]] + [p["exit"] for p in coverage]
    ends = [p["entry"] for p in coverage] + [dock]
    transit = []
    for start, end in zip(starts, ends):
        points = route_transit(
            start, end, scene["regions"], scene["bounds"], params["resolution"]
        )
        length = sum(
            math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(points, points[1:])
        )
        transit.append(
            dict(points=points, length=length, time=length / params["transit_speed"])
        )
    return dict(
        robot=name,
        coverage=coverage,
        transit=transit,
        total_time=sum(p["time"] for p in coverage + transit),
    )
