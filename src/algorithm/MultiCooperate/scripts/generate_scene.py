#!/usr/bin/env python3
"""Offline generation; no ROS import required when --aquaflow is supplied."""
import argparse
from pathlib import Path
import yaml
from multi_cooperate.scene.generator import generate_scene
from multi_cooperate.scene.storage import save_scene
from multi_cooperate.scene.stonefish_scene import build_preview

def main():
    p=argparse.ArgumentParser()
    p.add_argument("--config",type=Path,required=True)
    p.add_argument("--output",type=Path,required=True)
    p.add_argument("--aquaflow",type=Path,required=True)
    p.add_argument("--regions",type=int)
    p.add_argument("--seed",type=int)
    a=p.parse_args()
    def read(name):
        return yaml.safe_load((a.config/(name+".yaml")).read_text(encoding="utf-8"))
    cfg=read("scene")
    if a.regions is not None: cfg["region_count"]=a.regions
    if a.seed is not None: cfg["seed"]=a.seed
    scene=generate_scene(cfg,read("robots"),read("rendezvous"),read("planning"))
    a.output.mkdir(parents=True,exist_ok=True)
    save_scene(scene,a.output/"shared_scene.json")
    build_preview(scene,a.aquaflow,a.output/"preview.scn")
    print("Generated",a.output/"shared_scene.json","scene_id",scene["scene_id"])
if __name__=="__main__": main()
