#!/usr/bin/env python3
"""Called synchronously by roslaunch's param command before nodes are started."""
import argparse
import sys
from multi_cooperate.scene.bootstrap import prepare_preview

def main():
    p=argparse.ArgumentParser()
    for name in ("config","aquaflow","scene","scenario","trial"):
        p.add_argument("--"+name,required=True)
    p.add_argument("--trial-seed",type=int,default=100)
    p.add_argument("--trial-id",default="1")
    p.add_argument("--dynamic",action="store_true")
    a=p.parse_args()
    try:
        sid=prepare_preview(a.config,a.aquaflow,a.scene,a.scenario,a.trial,a.trial_seed,a.trial_id,dynamic=a.dynamic)
    except (ValueError,KeyError,TypeError,OSError) as e:
        print("Preview preparation failed: "+str(e),file=sys.stderr)
        return 1
    print(sid)
    return 0
if __name__=="__main__":sys.exit(main())
