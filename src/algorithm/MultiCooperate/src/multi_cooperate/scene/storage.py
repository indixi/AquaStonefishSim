import hashlib
import json
import math
import os
from pathlib import Path
from tempfile import NamedTemporaryFile

from multi_cooperate.planning.parameters import check_planning
from multi_cooperate.regions.geometry import (
    area,
    check_polygon,
    check_bounds,
    inside,
    number,
    separation,
)
from multi_cooperate.rendezvous.formation import check_formation


def scene_id(scene):
    payload = {k: v for k, v in scene.items() if k != "scene_id"}
    data = json.dumps(
        payload, sort_keys=True, separators=(",", ":"), allow_nan=False
    ).encode()
    return hashlib.sha256(data).hexdigest()[:16]


def check_generation(config):
    keys = {
        "bounds",
        "depth",
        "seed",
        "region_count",
        "vertices",
        "min_radius",
        "max_radius",
        "gap",
    }
    if not isinstance(config, dict) or set(config) != keys:
        raise ValueError("invalid generation configuration keys")
    check_bounds(config["bounds"])
    if (
        type(config["seed"]) is not int
        or type(config["region_count"]) is not int
        or config["region_count"] < 1
        or type(config["vertices"]) is not int
        or config["vertices"] < 3
        or not all(
            number(config[k]) for k in ("depth", "min_radius", "max_radius", "gap")
        )
        or not 0 < config["min_radius"] <= config["max_radius"]
        or config["gap"] < 0
        or config["depth"] < 0
    ):
        raise ValueError("invalid polygon generation parameters")


def validate_scene(scene):
    fields = {
        "schema_version",
        "scene_id",
        "frame_id",
        "bounds",
        "depth",
        "seed",
        "regions",
        "robots",
        "rendezvous",
        "planning",
        "generation",
    }
    if (
        not isinstance(scene, dict)
        or set(scene) != fields
        or type(scene["schema_version"]) is not int
        or scene["schema_version"] != 1
        or scene["frame_id"] != "world_ned"
    ):
        raise ValueError("invalid shared scene schema")
    bounds = scene["bounds"]
    generation = scene["generation"]
    check_generation(generation)
    if any(scene[k] != generation[k] for k in ("bounds", "depth", "seed")):
        raise ValueError("scene metadata disagrees with generation parameters")
    check_bounds(bounds)
    if (
        not number(scene["depth"])
        or scene["depth"] < 0
        or type(scene["seed"]) is not int
    ):
        raise ValueError("invalid depth or map seed")
    check_planning(scene["planning"])
    check_formation(scene["robots"], scene["rendezvous"], bounds, scene["depth"])
    regions = scene["regions"]
    if not isinstance(regions, list) or len(regions) != generation["region_count"]:
        raise ValueError("region count disagrees with generation parameters")
    seen = set()
    for i, r in enumerate(regions):
        if (
            not isinstance(r, dict)
            or set(r) != {"id", "vertices", "area", "probability"}
            or type(r["id"]) is not int
            or r["id"] < 1
        ):
            raise ValueError("invalid region record")
        vertices = r["vertices"]
        check_polygon(vertices)
        if len(vertices) != generation["vertices"]:
            raise ValueError("vertex count disagrees with generation parameters")
        if not all(inside(p, bounds) for p in vertices):
            raise ValueError("region outside bounds")
        if (
            not number(r["area"])
            or not math.isclose(area(vertices), r["area"])
            or r["id"] in seen
            or not number(r["probability"])
            or r["probability"] <= 0
        ):
            raise ValueError("invalid region attributes")
        seen.add(r["id"])
        if any(
            separation(vertices, q["vertices"]) < generation["gap"] - 1e-10
            for q in regions[:i]
        ):
            raise ValueError("regions violate configured separation")
    if not math.isclose(sum(r["probability"] for r in regions), 1, abs_tol=1e-10):
        raise ValueError("region probabilities must sum to one")
    if scene["scene_id"] != scene_id(scene):
        raise ValueError("scene ID does not match scene data")


def load_scene(path):
    scene = json.loads(Path(path).read_text(encoding="utf-8"))
    validate_scene(scene)
    return scene


def save_scene(scene, path):
    validate_scene(scene)
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with NamedTemporaryFile(
        mode="w", dir=str(path.parent), encoding="utf-8", delete=False
    ) as f:
        tmp = f.name
    try:
        Path(tmp).write_text(
            json.dumps(scene, ensure_ascii=False, indent=2, allow_nan=False) + "\n",
            encoding="utf-8",
        )
        os.replace(tmp, str(path))
    finally:
        if os.path.exists(tmp):
            os.unlink(tmp)
