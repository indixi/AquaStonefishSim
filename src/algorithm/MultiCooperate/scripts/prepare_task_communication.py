#!/usr/bin/env python3
"""Synchronous roslaunch prerequisite for the independent optical test."""
import argparse
import sys
from multi_cooperate.scene.communication import prepare_communication

def main():
    p=argparse.ArgumentParser()
    for name in ("config","mission","aquaflow","output"):p.add_argument("--"+name,required=True)
    p.add_argument("--round-id",type=int,default=1)
    p.add_argument("--led-illuminance",type=float,default=500.0)
    p.add_argument("--exposure-ev",type=float,default=-2.0)
    a=p.parse_args()
    try:print(prepare_communication(a.config,a.mission,a.aquaflow,a.output,a.round_id,a.led_illuminance,a.exposure_ev))
    except (ValueError,KeyError,TypeError,OSError) as e:
        print("Task communication preparation failed: "+str(e),file=sys.stderr);return 1
    return 0
if __name__=="__main__":sys.exit(main())
