#!/usr/bin/env python3
import json
from pathlib import Path
import yaml
import rospy
from nav_msgs.msg import Path as RosPath
from geometry_msgs.msg import PoseStamped
from visualization_msgs.msg import MarkerArray
from multi_cooperate.scene.storage import load_scene
from multi_cooperate.interfaces import plan_robot
from multi_cooperate.planning.coverage import plan_coverage
from multi_cooperate.visualization.markers import PALETTE, plan_markers, line, label

def path_message(points,z):
    msg=RosPath(); msg.header.frame_id="world_ned"
    for p in points:
        pose=PoseStamped(); pose.header.frame_id="world_ned"
        pose.pose.position.x=p[0];pose.pose.position.y=p[1];pose.pose.position.z=z
        pose.pose.orientation.w=1.0;msg.poses.append(pose)
    return msg
def main():
    rospy.init_node("local_planner")
    scene=load_scene(rospy.get_param("~scene_file"))
    name=rospy.get_param("~robot")
    decisions=yaml.safe_load(Path(rospy.get_param("~decisions_file")).read_text(encoding="utf-8"))
    result=plan_robot(scene,name,decisions[name])
    out=Path(rospy.get_param("~output_dir"))/name
    out.mkdir(parents=True,exist_ok=True)
    (out/"plan.json").write_text(json.dumps(result,indent=2),encoding="utf-8")
    color=PALETTE[[r["name"] for r in scene["robots"]].index(name)%4]
    pub=rospy.Publisher("planning/markers",MarkerArray,queue_size=1,latch=True)
    pub.publish(plan_markers(result,scene["depth"],color))
    publishers=[pub]
    for kind in ("coverage","transit"):
        for i,segment in enumerate(result[kind]):
            p=rospy.Publisher("planning/{}/{}".format(kind,i),RosPath,queue_size=1,latch=True)
            p.publish(path_message(segment["points"],scene["depth"]));publishers.append(p)
    # Every robot builds its own catalog, with stable mode identifiers.
    modes=MarkerArray(); catalog=[]
    for region in scene["regions"]:
        for mode in range(1,5):
            c=plan_coverage(region["vertices"],mode,scene["planning"],bounds=scene["bounds"])
            catalog.append(dict(c,region_id=region["id"],mode=mode))
            ns="R{}_M{}".format(region["id"],mode)
            modes.markers.append(line(ns,0,c["points"],scene["depth"]-0.01,PALETTE[mode-1],0.015))
            modes.markers.append(label(ns,1,"R{} M{} {:.1f}s".format(region["id"],mode,c["time"]),c["entry"],scene["depth"]-0.2,PALETTE[mode-1],0.12))
    (out/"coverage_catalog.json").write_text(json.dumps(catalog,indent=2),encoding="utf-8")
    p=rospy.Publisher("planning/modes",MarkerArray,queue_size=1,latch=True);p.publish(modes);publishers.append(p)
    rospy.loginfo("%s independently planned %.2fs",name,result["total_time"])
    rospy.spin()
if __name__=="__main__":
    try: main()
    except (ValueError,KeyError,OSError) as e:
        rospy.logfatal("Local planning failed: %s",e)
        raise
