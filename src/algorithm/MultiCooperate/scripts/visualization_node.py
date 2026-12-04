#!/usr/bin/env python3
import json
from pathlib import Path
import rospy
from visualization_msgs.msg import MarkerArray
from multi_cooperate.scene.storage import load_scene
from multi_cooperate.visualization.markers import scene_markers
def main():
    rospy.init_node("search_visualization")
    scene=load_scene(rospy.get_param("~scene_file"))
    trial=None
    if rospy.get_param("~show_target",False):
        trial=json.loads(Path(rospy.get_param("~trial_file")).read_text(encoding="utf-8"))
        if trial["scene_id"]!=scene["scene_id"]: raise ValueError("trial belongs to another scene")
        if trial["target_region_id"] not in [r["id"] for r in scene["regions"]]: raise ValueError("unknown target region")
    pub=rospy.Publisher("/multi_cooperate/scene",MarkerArray,queue_size=1,latch=True)
    pub.publish(scene_markers(scene,trial))
    rospy.spin()
if __name__=="__main__": main()
