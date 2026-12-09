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
def probability_color(fraction):
    """Sequential blue-to-teal scale, shared by regions and the numeric legend."""
    t = max(0., min(1., fraction))
    return (.10 + .16*t, .28 + .46*t, .40 + .32*t)


def ring(ns, mid, center, radius, depth, color, width=.012):
    points = [[center[0] + radius*math.cos(k*math.tau/64),
               center[1] + radius*math.sin(k*math.tau/64)] for k in range(65)]
    return line(ns, mid, points, depth, color, width)


def reference_markers(scene):
    """Diagram reference plane, not simulated seabed or measured bathymetry."""
    z = scene['depth']
    xmin, xmax, ymin, ymax = scene['bounds']
    width, height = xmax-xmin, ymax-ymin
    margin = .7
    floor = marker('map_floor', 0, Marker.CUBE, z, (.035, .105, .145))
    floor.pose.position = Point((xmin+xmax)/2, (ymin+ymax)/2, z+.48)
    floor.scale.x, floor.scale.y, floor.scale.z = width+2*margin, height+2*margin, .08
    grid = marker('map_grid', 0, Marker.LINE_LIST, z, (.24, .43, .49), .22)
    grid.scale.x = .007
    # Limit the number of lines for larger configured maps; spacing stays metric.
    spacing = max(1, math.ceil(max(width, height)/24))
    for x in range(math.ceil(xmin/spacing)*spacing, math.floor(xmax)+1, spacing):
        grid.points.extend([Point(x, ymin, z+.42), Point(x, ymax, z+.42)])
    for y in range(math.ceil(ymin/spacing)*spacing, math.floor(ymax)+1, spacing):
        grid.points.extend([Point(xmin, y, z+.42), Point(xmax, y, z+.42)])
    border = [(xmin,ymin), (xmax,ymin), (xmax,ymax), (xmin,ymax), (xmin,ymin)]
    out = [floor, grid, line('map_extent', 0, border, z+.40, (.30,.49,.55), .016)]
    ticks = marker('map_ticks', 0, Marker.LINE_LIST, z, (.42,.62,.67), .8)
    ticks.scale.x = .012
    major = spacing*2
    for i, x in enumerate(range(math.ceil(xmin/major)*major, math.floor(xmax)+1, major)):
        ticks.points.extend([Point(x,ymax,z+.40), Point(x,ymax+.10,z+.40)])
        out.append(label('map_coordinates_x',i,str(x),[x,ymax+.27],z+.37,(.60,.73,.77),.12))
    for i, y in enumerate(range(math.ceil(ymin/major)*major, math.floor(ymax)+1, major)):
        ticks.points.extend([Point(xmin,y,z+.40), Point(xmin-.10,y,z+.40)])
        out.append(label('map_coordinates_y',i,str(y),[xmin-.28,y],z+.37,(.60,.73,.77),.12))
    out.append(ticks)
    out.extend([
        label('scene_legend',0,'MULTI-AUV  /  COOPERATIVE SEARCH',[(xmin+xmax)/2,ymin-1.05],z,(.85,.94,.96),.24),
        label('scene_legend',1,'{} regions   |   planning depth {:.1f} m   |   grid {} m'.format(
            len(scene['regions']),z,spacing),[(xmin+xmax)/2,ymin-.69],z,(.51,.69,.74),.14),
        label('scene_legend',2,'X / NORTH [m]',[(xmin+xmax)/2,ymax+.58],z+.37,(.60,.73,.77),.13),
        label('scene_legend',3,'Y / EAST [m]',[xmin-.35,ymin-.20],z+.37,(.60,.73,.77),.13),
    ])
    # NED: +X north, +Y east, +Z down. Compass matches coordinates, not camera yaw.
    origin = [xmax+.95, ymin+.25]
    for i, (delta, name) in enumerate((((.65,0),'N'), ((0,.65),'E'))):
        end = [origin[k]+delta[k] for k in (0,1)]
        arrow = marker('map_compass',i,Marker.ARROW,z,(.59,.78,.81),.9)
        arrow.scale.x, arrow.scale.y, arrow.scale.z = .018,.07,.12
        arrow.points = [Point(*origin,z+.1),Point(*end,z+.1)]
        out.extend([arrow,label('map_compass_labels',i,name,
            [end[k]+delta[k]*.25 for k in (0,1)],z+.1,(.73,.87,.89),.15)])
    # Quantitative legend uses the exact same opaque colors as the area fill.
    maximum = max(r['probability'] for r in scene['regions'])
    bar_x, bar_y = xmax+1.0, ymin+height*.39
    length = min(2.4, height*.36)
    out.append(label('probability_legend_title',0,'TARGET PRIOR',[bar_x,bar_y-.35],z,(.70,.85,.88),.14))
    for i in range(24):
        tile = marker('probability_legend',i,Marker.CUBE,z,probability_color(i/23))
        tile.pose.position = Point(bar_x,bar_y+length*(i+.5)/24,z+.08)
        tile.scale.x, tile.scale.y, tile.scale.z = .18,length/24+.001,.008
        out.append(tile)
    for i in range(3):
        out.append(label('probability_legend_ticks',i,'{:.1f}%'.format(100*maximum*i/2),
            [bar_x+.45,bar_y+length*i/2],z,(.66,.80,.84),.13))
    # A compact key below the chart; robot names stay tied to their path colors.
    for i, robot in enumerate(scene['robots']):
        x = xmin + width*(i+.5)/len(scene['robots'])
        color = PALETTE[i%len(PALETTE)]
        out.append(line('robot_legend',i,[[x-.65,ymax+1.1],[x-.20,ymax+1.1]],z,color,.035))
        out.append(label('robot_legend_labels',i,robot['name'],[x+.45,ymax+1.1],z,color,.16))
    out.append(label('path_legend',0,'Solid: coverage  /  Dashed: transit  /  Bold: actual',
        [(xmin+xmax)/2,ymax+1.48],z,(.57,.73,.78),.14))
    return out


def scene_markers(scene, trial=None, orientations=None):
    out = MarkerArray()
    z = scene['depth']
    orientations = orientations or {}
    out.markers.extend(reference_markers(scene))
    maximum = max(r['probability'] for r in scene['regions'])
    for i, r in enumerate(scene['regions']):
        vertices, probability = r['vertices'], r['probability']
        color = probability_color(probability/maximum if maximum else 0.)
        fill = marker('regions',i,Marker.TRIANGLE_LIST,z,color)
        fill.points = [Point(float(q[0]),float(q[1]),z+.10)
                       for j in range(1,len(vertices)-1) for q in (vertices[0],vertices[j+1],vertices[j])]
        outline = line('boundaries',i,vertices+[vertices[0]],z+.07,(.41,.69,.74),.014)
        center = [sum(q[k] for q in vertices)/len(vertices) for k in (0,1)]
        out.markers.extend([fill,outline,label('region_labels',i,
            'R{:02d} | {:.1f}%'.format(r['id'],100*probability),center,z-.26,(.91,.97,.98),.145)])
        if trial and trial['target_region_id'] == r['id']:
            out.markers.extend([
                line('target_truth',i,vertices+[vertices[0]],z-.01,(1.,.57,.36),.035),
                label('target_truth_labels',i,'TARGET (truth)',[center[0],center[1]+.25],z-.28,(1.,.65,.45),.12)])
    for i, robot in enumerate(scene['robots']):
        x,y,rz,yaw = robot['pose']
        color = PALETTE[i%len(PALETTE)]
        halo = ring('robot_locator',i,[x,y],.28,rz+.04,color,.016)
        halo.color.a = .7
        out.markers.extend([robot_marker(robot,i,orientations.get(robot['name'])),halo,
            label('robot_labels',i,robot['name'],[x,y],rz-.40,color,.15)])
    idx = 0
    for g in scene['rendezvous']:
        poses = list(g['poses'].values())
        center = [sum(p[k] for p in poses)/len(poses) for k in (0,1)]
        radius = max(math.dist(center,p[:2]) for p in poses)+.25
        circle = [[center[0]+radius*math.cos(k*math.tau/64),center[1]+radius*math.sin(k*math.tau/64)] for k in range(65)]
        out.markers.append(dashed('meeting_envelope',g['id'],circle,z+.17,(.57,.71,.75),.012,.08,.09))
        out.markers.append(label('meeting_labels',g['id'],'G{:02d}'.format(g['id']),
            [center[0],center[1]-radius-.18],z-.05,(.70,.83,.86),.15))
        for name, pose in g['poses'].items():
            x,y,rz,yaw = pose
            station = ring('meeting_stations',idx,[x,y],.12,rz+.10,(.51,.67,.72),.01)
            arrow = marker('rendezvous',idx,Marker.ARROW,rz,(.51,.67,.72),.65)
            arrow.scale.x,arrow.scale.y,arrow.scale.z = .016,.055,.07
            arrow.points = [Point(x,y,rz+.09),Point(x+.25*math.cos(yaw),y+.25*math.sin(yaw),rz+.09)]
            out.markers.extend([station,arrow])
            idx += 1
    return out

def plan_markers(result,depth,color):
    out=MarkerArray()
    for i,c in enumerate(result["coverage"]):
        out.markers.extend([line("coverage",i,c["points"],depth-0.03,color,0.013),
            label("coverage_times",i,"R{} M{} {:.1f}s".format(c["region_id"],c["mode"],c["time"]),c["entry"],depth-0.25,color,.13)])
        for key,col in (("entry",(.64,.91,.82)),("exit",(.96,.63,.43))):
            m=marker(key,i,Marker.SPHERE,depth,col);m.scale.x=m.scale.y=m.scale.z=0.06
            m.pose.position=Point(c[key][0],c[key][1],depth-0.03);out.markers.append(m)
    for i,t in enumerate(result["transit"]):
        out.markers.append(dashed("transit",i,t["points"],depth-0.02,color))
    if result["coverage"]:
        out.markers.append(label("total_time",0,"{} total {:.1f}s".format(result["robot"],result["total_time"]),result["coverage"][0]["entry"],depth-0.5,color))
    return out
