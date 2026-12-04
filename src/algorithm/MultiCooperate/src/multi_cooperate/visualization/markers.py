"""ROS rendering only: planning and experiment state live outside this module."""
import math
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray

PALETTE=[(0.1,0.7,1.0),(1.0,0.5,0.1),(0.6,0.3,1.0),(0.2,0.9,0.5)]
def marker(ns,mid,kind,depth,color=(1,1,1),alpha=1.0):
    m=Marker()
    m.header.frame_id="world_ned"
    m.ns=ns; m.id=mid; m.type=kind; m.action=Marker.ADD
    m.pose.orientation.w=1
    m.color.r,m.color.g,m.color.b=color; m.color.a=alpha
    m.scale.x=m.scale.y=m.scale.z=1.0
    return m
def line(ns,mid,points,depth,color,width=0.025):
    m=marker(ns,mid,Marker.LINE_STRIP,depth,color)
    m.scale.x=width
    m.points=[Point(float(p[0]),float(p[1]),depth) for p in points]
    return m
def label(ns,mid,text,point,depth,color=(1,1,1),size=0.17):
    m=marker(ns,mid,Marker.TEXT_VIEW_FACING,depth,color)
    m.text=text; m.scale.z=size
    m.pose.position=Point(float(point[0]),float(point[1]),depth)
    return m
def scene_markers(scene,trial=None):
    out=MarkerArray(); z=scene["depth"]
    for i,r in enumerate(scene["regions"]):
        v=r["vertices"]; p=r["probability"]
        color=(p,0.25+0.65*p,1-p*0.7)
        m=marker("regions",i,Marker.TRIANGLE_LIST,z,color,0.38)
        m.points=[Point(float(q[0]),float(q[1]),z) for j in range(1,len(v)-1) for q in (v[0],v[j],v[j+1])]
        out.markers.extend([m,line("boundaries",i,v+[v[0]],z,color)])
        center=[sum(q[k] for q in v)/len(v) for k in (0,1)]
        out.markers.append(label("region_labels",i,"R{}  p={:.3f}  A={:.2f}m2".format(r["id"],p,r["area"]),center,z-0.12))
        if trial and trial["target_region_id"]==r["id"]:
            out.markers.append(line("target_truth",i,v+[v[0]],z-0.02,(1,0.1,0.1),0.09))
    for i,r in enumerate(scene["robots"]):
        x,y,rz,yaw=r["pose"]
        m=marker("robots",i,Marker.MESH_RESOURCE,rz,PALETTE[i%4])
        m.mesh_resource="package://aquaflow_stonefish/model/robot/bricsbot/bot_shark_stonefish.obj"
        m.pose.position=Point(x,y,rz)
        # Same mesh roll/yaw correction as the existing BricsBot URDF.
        a=-math.pi/2; b=yaw-math.pi/2
        m.pose.orientation.x=math.sin(a/2)*math.cos(b/2)
        m.pose.orientation.y=math.sin(a/2)*math.sin(b/2)
        m.pose.orientation.z=math.cos(a/2)*math.sin(b/2)
        m.pose.orientation.w=math.cos(a/2)*math.cos(b/2)
        out.markers.extend([m,label("robot_labels",i,r["name"],[x,y],rz-0.35,PALETTE[i%4])])
    idx=0
    for g in scene["rendezvous"]:
        for name,pose in g["poses"].items():
            x,y,rz,yaw=pose
            m=marker("rendezvous",idx,Marker.ARROW,rz,(1,1,0.1))
            m.scale.x=0.045; m.scale.y=0.10; m.scale.z=0.12
            m.points=[Point(x,y,rz-0.05),Point(x+0.55*math.cos(yaw),y+0.55*math.sin(yaw),rz-0.05)]
            out.markers.extend([m,label("meeting_labels",idx,"G{} {}".format(g["id"],name),[x,y],rz-0.55)])
            idx+=1
    return out
def plan_markers(result,depth,color):
    out=MarkerArray()
    for i,c in enumerate(result["coverage"]):
        out.markers.extend([line("coverage",i,c["points"],depth-0.03,color,0.045),
            label("coverage_times",i,"R{} M{} {:.1f}s".format(c["region_id"],c["mode"],c["time"]),c["entry"],depth-0.25,color)])
        for key,col in (("entry",(0.1,1,0.1)),("exit",(1,0.1,0.1))):
            m=marker(key,i,Marker.SPHERE,depth,col);m.scale.x=m.scale.y=m.scale.z=0.12
            m.pose.position=Point(c[key][0],c[key][1],depth-0.03);out.markers.append(m)
    for i,t in enumerate(result["transit"]):
        out.markers.append(line("transit",i,t["points"],depth-0.02,color,0.022))
    if result["coverage"]:
        out.markers.append(label("total_time",0,"{} total {:.1f}s".format(result["robot"],result["total_time"]),result["coverage"][0]["entry"],depth-0.5,color))
    return out
