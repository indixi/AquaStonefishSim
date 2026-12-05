#!/usr/bin/env python3
import json
import math
import threading
from pathlib import Path
import rospy
from nav_msgs.msg import Odometry
from visualization_msgs.msg import MarkerArray
from multi_cooperate.scene.storage import load_scene
from multi_cooperate.visualization.markers import scene_markers

class Visualization:
    def __init__(self):
        self.lock=threading.RLock()
        self.orientations={}
        self.scene=load_scene(rospy.get_param("~scene_file"));self.trial=None
        if rospy.get_param("~show_target",False):
            self.trial=json.loads(Path(rospy.get_param("~trial_file")).read_text(encoding="utf-8"))
            if self.trial["scene_id"]!=self.scene["scene_id"]:raise ValueError("trial belongs to another scene")
            if self.trial["target_region_id"] not in [r["id"] for r in self.scene["regions"]]:raise ValueError("unknown target region")
        self.pub=rospy.Publisher("/multi_cooperate/scene",MarkerArray,queue_size=1,latch=True)
        self.publish()
        if rospy.get_param("~live",False):
            self.subs=[rospy.Subscriber("/"+r["name"]+"/odometry",Odometry,self.observe,callback_args=r["name"],queue_size=1) for r in self.scene["robots"]]
            self.timer=rospy.Timer(rospy.Duration(.2),self.publish)
    def observe(self,msg,name):
        with self.lock:
            p=msg.pose.pose.position;q=msg.pose.pose.orientation
            self.orientations[name]=(q.x,q.y,q.z,q.w)
            yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            next(r for r in self.scene["robots"] if r["name"]==name)["pose"]=[p.x,p.y,p.z,yaw]
    def publish(self,event=None):
        with self.lock:self.pub.publish(scene_markers(self.scene,self.trial,self.orientations))
if __name__=="__main__":
    rospy.init_node("search_visualization");node=Visualization();rospy.spin()
