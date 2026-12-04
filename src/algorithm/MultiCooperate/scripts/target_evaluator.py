#!/usr/bin/env python3
"""Simulation-only truth evaluator. Planning and allocation never read the trial."""
import json
from pathlib import Path
import rospy
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool
from multi_cooperate.interfaces import load_scene,point_in_region

class Evaluator:
    def __init__(self):
        scene=load_scene(rospy.get_param("~scene_file"))
        trial=json.loads(Path(rospy.get_param("~trial_file")).read_text(encoding="utf-8"))
        if trial["scene_id"]!=scene["scene_id"]:raise ValueError("trial scene mismatch")
        self.vertices=next(r["vertices"] for r in scene["regions"] if r["id"]==trial["target_region_id"])
        self.pubs={r["name"]:rospy.Publisher("/"+r["name"]+"/mission/found",Bool,queue_size=1,latch=True) for r in scene["robots"]}
        self.found=set()
        self.subs=[rospy.Subscriber("/"+name+"/odometry",Odometry,self.observe,callback_args=name,queue_size=1) for name in self.pubs]
    def observe(self,msg,name):
        p=msg.pose.pose.position
        if name not in self.found and point_in_region([p.x,p.y],self.vertices):
            self.found.add(name);self.pubs[name].publish(Bool(data=True))
if __name__=="__main__":
    rospy.init_node("target_evaluator");node=Evaluator();rospy.spin()
