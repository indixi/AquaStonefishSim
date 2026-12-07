import copy
import math
import random

from multi_cooperate.regions.geometry import area, separation, check_polygon
from multi_cooperate.scene.storage import check_generation, scene_id, validate_scene
from multi_cooperate.planning.parameters import check_planning


def generate_scene(config, robots, rendezvous, planning, reserved=()):
    check_generation(config)
    bounds = config["bounds"]
    check_planning(planning)
    count, n = config["region_count"], config["vertices"]
    low, high, gap = config["min_radius"], config["max_radius"], config["gap"]
    rng = random.Random(config["seed"])
    for polygon in reserved:
        check_polygon(polygon)
    regions = []
    for _ in range(max(500, 100 * count)):
        radius = rng.uniform(low, high)
        # Turning circles may extend beyond the polygon ends.
        slack = min(bounds[1] - bounds[0], bounds[3] - bounds[2]) - 2 * radius
        if slack < 0:
            continue
        margin = radius + min(
            slack / 4, 2 * planning["turn_radius"] + planning["sw"] / 2
        )
        cx = rng.uniform(bounds[0] + margin, bounds[1] - margin)
        cy = rng.uniform(bounds[2] + margin, bounds[3] - margin)
        phase = rng.uniform(0, 2 * math.pi)
        angles = [
            phase + (i + rng.uniform(-0.22, 0.22)) * 2 * math.pi / n for i in range(n)
        ]
        vertices = [
            [cx + radius * math.cos(t), cy + radius * math.sin(t)] for t in angles
        ]
        if any(separation(vertices, polygon) <= 1e-8 for polygon in reserved):
            continue
        if any(separation(vertices, q["vertices"]) < gap for q in regions):
            continue
        regions.append(
            dict(
                id=len(regions) + 1,
                vertices=vertices,
                area=area(vertices),
                probability=rng.uniform(0.1, 1),
            )
        )
        if len(regions) == count:
            break
    if len(regions) != count:
        raise ValueError(
            "could not place requested regions with given size and clearance"
        )
    total = sum(r["probability"] for r in regions)
    for r in regions:
        r["probability"] /= total
    scene = copy.deepcopy(
        dict(
            schema_version=1,
            frame_id="world_ned",
            generation=config,
            bounds=bounds,
            depth=config["depth"],
            seed=config["seed"],
            regions=regions,
            robots=robots,
            rendezvous=rendezvous,
            planning=planning,
        )
    )
    scene["scene_id"] = scene_id(scene)
    validate_scene(scene)
    return scene
