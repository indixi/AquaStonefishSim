#!/usr/bin/env python3
import argparse, json
from pathlib import Path
from multi_cooperate.scene.storage import load_scene
from multi_cooperate.interfaces import sample_trial
def main():
    p=argparse.ArgumentParser()
    p.add_argument("--scene",type=Path,required=True)
    p.add_argument("--seed",type=int,required=True)
    p.add_argument("--trial-id",default="1")
    p.add_argument("--output",type=Path,required=True)
    a=p.parse_args()
    trial=sample_trial(load_scene(a.scene),a.seed,a.trial_id)
    a.output.parent.mkdir(parents=True,exist_ok=True)
    a.output.write_text(json.dumps(trial,ensure_ascii=False,indent=2),encoding="utf-8")
    print("Trial saved to",a.output)
if __name__=="__main__": main()
