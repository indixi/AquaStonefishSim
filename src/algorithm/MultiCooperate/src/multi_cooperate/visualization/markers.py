"""ROS rendering only: planning and experiment state live outside this module."""
import math
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray

PALETTE=[(1.0,.71,.20),(.31,.75,1.0),(.78,.53,.96),(.2,.9,.5)]
ROBOT_MESH="package://aquaflow_stonefish/model/robot/bricsbot/bricsbot_stonefish_baked.obj"

def quaternion_product(a,b):
    x,y,z,w=a;u,v,s,t=b
    return (w*u+x*t+y*s-z*v,w*v-x*s+y*t+z*u,w*s+x*v-y*u+z*t,w*t-x*u-y*v-z*s)

def robot_marker(robot,index,orientation=None):
    x,y,z,yaw=robot['pose']
    body=orientation or (0.,0.,math.sin(yaw/2),math.cos(yaw/2))
    # Match the current Stonefish visual, not the differently aligned old OBJ.
    correction=(-math.sqrt(.5),0.,0.,math.sqrt(.5))
    offset=quaternion_product(quaternion_product(body,(-.0008,0.,-.002,0.)),(-body[0],-body[1],-body[2],body[3]))
    m=marker('robots',index,Marker.MESH_RESOURCE,z,(1.,1.,1.))
    m.mesh_resource=ROBOT_MESH;m.mesh_use_embedded_materials=True
    m.pose.position=Point(x+offset[0],y+offset[1],z+offset[2])
    q=quaternion_product(body,correction)
    m.pose.orientation.x,m.pose.orientation.y,m.pose.orientation.z,m.pose.orientation.w=q
    return m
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
def dashed(ns,mid,points,depth,color,width=.014,dash=.16,gap=.10):
    m=marker(ns,mid,Marker.LINE_LIST,depth,color,.65);m.scale.x=width
    offset=0.
    for a,b in zip(points,points[1:]):
        length=math.dist(a,b)
        if length<1e-10:continue
        travelled=0.
        while travelled<length-1e-10:
            phase=offset%(dash+gap)
            step=min(length-travelled,(dash if phase<dash else dash+gap)-phase)
            if phase<dash and step>1e-10:
                m.points.extend(Point(a[0]+(b[0]-a[0])*t/length,a[1]+(b[1]-a[1])*t/length,depth)
                                for t in (travelled,travelled+step))
            travelled+=max(step,1e-9);offset+=max(step,1e-9)
    return m

def label(ns,mid,text,point,depth,color=(1,1,1),size=0.17):
    m=marker(ns,mid,Marker.TEXT_VIEW_FACING,depth,color)
    m.text=text; m.scale.z=size
    m.pose.position=Point(float(point[0]),float(point[1]),depth)
    return m
def scene_markers(scene,trial=None,orientations=None):
    out=MarkerArray(); z=scene["depth"]
    orientations=orientations or {}
    xmin,xmax,ymin,ymax=scene['bounds']
    floor=marker('map_floor',0,Marker.CUBE,z,(.035,.055,.085),.95)
    floor.pose.position=Point((xmin+xmax)/2,(ymin+ymax)/2,z+.18)
    floor.scale.x=xmax-xmin;floor.scale.y=ymax-ymin;floor.scale.z=.025
    grid=marker('map_grid',0,Marker.LINE_LIST,z,(.18,.27,.35),.24);grid.scale.x=.008
    for x in range(math.ceil(xmin),math.floor(xmax)+1):grid.points.extend([Point(x,ymin,z+.15),Point(x,ymax,z+.15)])
    for y in range(math.ceil(ymin),math.floor(ymax)+1):grid.points.extend([Point(xmin,y,z+.15),Point(xmax,y,z+.15)])
    out.markers.extend([floor,grid,line('map_extent',0,[(xmin,ymin),(xmax,ymin),(xmax,ymax),(xmin,ymax),(xmin,ymin)],z+.14,(.32,.45,.54),.018)])
    out.markers.append(label('scene_legend',0,'SEARCH MISSION  |  {} regions'.format(len(scene['regions'])),
                             [xmin+2.0,ymin-.55],z-.2,(.85,.93,1.),.22))
    out.markers.append(label('scene_legend',1,'Fill: target probability   /   Solid: coverage   /   Dashed: transit',
                             [(xmin+xmax)/2,ymax+.45],z-.2,(.6,.72,.82),.15))
    for i,robot in enumerate(scene['robots']):
        out.markers.append(label('scene_legend',i+2,robot['name'],[xmax-3.5+i*1.4,ymin-.55],z-.2,PALETTE[i%4],.17))
    max_probability=max(r['probability'] for r in scene['regions'])
    for i,r in enumerate(scene["regions"]):
        v=r["vertices"]; p=r["probability"]
        strength=p/max_probability if max_probability else 0.
        color=(.12+.12*strength,.38+.38*strength,.55+.28*strength)
        m=marker("regions",i,Marker.TRIANGLE_LIST,z,color,.22+.23*strength)
        m.points=[Point(float(q[0]),float(q[1]),z+.08) for j in range(1,len(v)-1) for q in (v[0],v[j+1],v[j])]
        out.markers.extend([m,line("boundaries",i,v+[v[0]],z,color)])
        center=[sum(q[k] for q in v)/len(v) for k in (0,1)]
        out.markers.append(label("region_labels",i,"R{:02d}  {:.1f}%".format(r["id"],100*p),center,z-.38,(.88,.95,1.),.14))
        if trial and trial["target_region_id"]==r["id"]:
            out.markers.append(line("target_truth",i,v+[v[0]],z-.01,(1.,.48,.38),.045))
    for i,r in enumerate(scene["robots"]):
        x,y,rz,yaw=r["pose"]
        m=robot_marker(r,i,orientations.get(r['name']))
        out.markers.extend([m,label("robot_labels",i,r["name"],[x,y],rz-.33,PALETTE[i%4],.14)])
    idx=0
    for g in scene["rendezvous"]:
        poses=list(g['poses'].values())
        center=[sum(p[k] for p in poses)/len(poses) for k in (0,1)]
        out.markers.append(label('meeting_labels',g['id'],'G{}'.format(g['id']),[center[0],center[1]-.65],z-.15,(.66,.75,.83),.14))
        for name,pose in g["poses"].items():
            x,y,rz,yaw=pose
            m=marker("rendezvous",idx,Marker.ARROW,rz,(.61,.72,.79),.55)
            m.scale.x=.025; m.scale.y=.065; m.scale.z=.08
            m.points=[Point(x,y,rz+.04),Point(x+.35*math.cos(yaw),y+.35*math.sin(yaw),rz+.04)]
            out.markers.append(m)
            idx+=1
    return out
def plan_markers(result,depth,color):
    out=MarkerArray()
    for i,c in enumerate(result["coverage"]):
        out.markers.extend([line("coverage",i,c["points"],depth-0.03,color,0.019),
            label("coverage_times",i,"R{} M{} {:.1f}s".format(c["region_id"],c["mode"],c["time"]),c["entry"],depth-0.25,color,.13)])
        for key,col in (("entry",(0.1,1,0.1)),("exit",(1,0.1,0.1))):
            m=marker(key,i,Marker.SPHERE,depth,col);m.scale.x=m.scale.y=m.scale.z=0.075
            m.pose.position=Point(c[key][0],c[key][1],depth-0.03);out.markers.append(m)
    for i,t in enumerate(result["transit"]):
        out.markers.append(dashed("transit",i,t["points"],depth-0.02,color))
    if result["coverage"]:
        out.markers.append(label("total_time",0,"{} total {:.1f}s".format(result["robot"],result["total_time"]),result["coverage"][0]["entry"],depth-0.5,color))
    return out
