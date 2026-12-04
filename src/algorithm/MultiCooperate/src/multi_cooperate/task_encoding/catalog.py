"""Predeployed scene-bound numbering table, shared by all robot endpoints."""
import hashlib
import json
from multi_cooperate.scene.storage import validate_scene
from multi_cooperate.allocation.fixed import validate_mission

def digest(catalog):
    body={k:v for k,v in catalog.items() if k!="catalog_id"}
    return hashlib.sha256(json.dumps(body,sort_keys=True,separators=(",",":"),allow_nan=False).encode()).hexdigest()

def _content(scene):
    validate_scene(scene)
    leaders=[r["name"] for r in scene["robots"] if r["role"]=="leader"]
    followers=sorted(r["name"] for r in scene["robots"] if r["role"]=="follower")
    if len(leaders)!=1 or len(followers)!=2:raise ValueError("one leader and two followers required")
    return dict(schema_version=2,scene_id=scene["scene_id"],
                addresses={n:i+1 for i,n in enumerate(leaders+followers)},
                regions=sorted(r["id"] for r in scene["regions"]),modes=[1,2,3,4],
                rendezvous=sorted(d["id"] for d in scene["rendezvous"]),
                target_classes=[1],max_rounds=31,max_visits=len(scene["regions"]),max_results=len(scene["regions"]))

def build_catalog(scene,mission=None):
    if mission is not None:
        validate_mission(scene,mission)
        if any(row["id"]>31 for row in mission["rounds"]):raise ValueError("business round_id must fit 1..31")
    catalog=_content(scene);catalog["catalog_id"]=digest(catalog)
    return catalog

def validate_catalog(catalog,scene):
    expected=build_catalog(scene)
    if not isinstance(catalog,dict) or catalog!=expected:raise ValueError("catalog scene, numbering or checksum mismatch")
    return catalog
