"""Convex-region coverage: clipped sweeps and an internal rounded boundary pass."""
import math
from multi_cooperate.planning.parameters import check_planning
from multi_cooperate.planning.turns import arc, in_bounds, metrics, sample
from multi_cooperate.regions.geometry import check_polygon, edges, check_bounds, point_in_region


def frame(vertices):
    candidates=[]
    for a,b in edges(vertices):
        theta=math.atan2(b[1]-a[1],b[0]-a[0])%math.pi
        u,v=math.cos(theta),math.sin(theta)
        ys=[-x*v+y*u for x,y in vertices]
        candidates.append((max(ys)-min(ys),theta))
    return min(candidates)[1]


def scanlines(vertices, planning):
    theta=frame(vertices);u,v=math.cos(theta),math.sin(theta)
    poly=[(x*u+y*v,-x*v+y*u) for x,y in vertices]
    low,high=min(y for x,y in poly),max(y for x,y in poly)
    # Reserve at least 10% of swath for rounding displacement.
    ds=planning['sw']*min(1-planning['overlap'],.8)
    count=max(1,math.ceil((high-low)/ds))
    centers=([(low+high)/2] if count==1 else
             [low+ds/2+i*(high-low-ds)/(count-1) for i in range(count)])
    lines=[]
    for y in centers:
        xs=[]
        for (x1,y1),(x2,y2) in edges(poly):
            if abs(y2-y1)>1e-12 and min(y1,y2)-1e-12<=y<=max(y1,y2)+1e-12:
                xs.append(x1+(y-y1)*(x2-x1)/(y2-y1))
        lines.append([[x*u-y*v,x*v+y*u] for x in (min(xs),max(xs))])
    return theta,lines


def boundary_cycle(entry, vertices):
    # Insert the sweep entry into its supporting boundary edge, then walk once.
    def distance(a,b):
        return abs((b[0]-a[0])*(entry[1]-a[1])-(b[1]-a[1])*(entry[0]-a[0]))/math.dist(a,b)
    edge=min(range(len(vertices)),key=lambda i:distance(vertices[i],vertices[(i+1)%len(vertices)]))
    return [entry]+[vertices[(edge+1+i)%len(vertices)] for i in range(len(vertices))]+[entry]


def rounded_path(raw, radius, deviation):
    """Each fillet lies inside its corner triangle, hence inside the convex region.

    Trim <= deviation bounds the displacement of every removed line point.
    Quarter-edge trim prevents adjacent fillets from overlapping.
    """
    points=[raw[0]]
    for q in raw[1:]:
        if math.dist(q,points[-1])>1e-10:points.append(q)
    parts=[];last=points[0]
    for a,b,c in zip(points,points[1:],points[2:]):
        la,lb=math.dist(a,b),math.dist(b,c)
        u=[(b[k]-a[k])/la for k in (0,1)];v=[(c[k]-b[k])/lb for k in (0,1)]
        signed=math.atan2(u[0]*v[1]-u[1]*v[0],u[0]*v[0]+u[1]*v[1])
        angle=abs(signed)
        if angle<1e-9:
            continue
        if math.pi-angle<1e-8:
            raise ValueError('coverage contains an unrecoverable reversal')
        tangent=math.tan(angle/2)
        trim=min(radius*tangent,la*.25,lb*.25,deviation)
        r=trim/tangent
        start=[b[k]-trim*u[k] for k in (0,1)]
        end=[b[k]+trim*v[k] for k in (0,1)]
        sign=1 if signed>0 else -1
        center=[start[0]-sign*r*u[1],start[1]+sign*r*u[0]]
        parts.append((('line',last,start),0.))
        parts.append((arc(start,end,center,sign),r));last=end
    parts.append((('line',last,points[-1]),0.))
    return parts


def plan_coverage(vertices, mode, planning, bounds=None):
    check_polygon(vertices);check_planning(planning)
    if bounds is not None:check_bounds(bounds)
    if type(mode) is not int or mode not in (1,2,3,4):raise ValueError('coverage mode must be 1, 2, 3 or 4')
    _,lines=scanlines(vertices,planning)
    if mode>=3:lines.reverse()
    sweep=[]
    for i,line in enumerate(lines):
        sweep.extend(reversed(line) if (i+(mode in (2,4)))%2 else line)
    # The original polygon remains the searched area, including acute corners.
    # Boundary + clipped rows cover it within ds/2; fillets use only spare swath.
    ds=planning['sw']*min(1-planning['overlap'],.8)
    deviation=(planning['sw']-ds)*.45
    raw=boundary_cycle(sweep[0],vertices)+sweep[1:]
    pieces=rounded_path(raw,planning['turn_radius'],deviation)
    points=[];straight=angle=length=arc_length=0.;radii=[]
    for part,r in pieces:
        if not in_bounds([part],r,bounds):raise ValueError('scan extends outside world bounds')
        a,b,c=metrics([part],r);straight+=a;angle+=b;length+=c
        if part[0]=='arc':arc_length+=c;radii.append(r)
        sampled=sample([part],r,planning['sample_step'])
        points.extend(sampled if not points else sampled[1:])
    if not all(point_in_region(p,vertices) for p in points):raise ValueError('coverage centerline leaves region')
    return dict(mode=mode,points=points,entry=points[0],exit=points[-1],
                straight_length=straight,turn_angle=angle,arc_length=arc_length,
                turn_radii=radii,length=length,time=length/planning['coverage_speed'],
                boundary_pass=True)
