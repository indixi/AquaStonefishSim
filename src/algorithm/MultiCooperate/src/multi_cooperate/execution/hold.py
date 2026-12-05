"""Local station keeping at the configured initial communication pose."""
import math
from .avoidance import safe_velocity
from .follower import DEFAULTS,clipped,wrap
from multi_cooperate.planning.transit import ConvexObstacle
from multi_cooperate.regions.geometry import inside,number

class StandbyHold:
    def __init__(self,scene,name,config):
        if not isinstance(config,dict) or set(config)-set(DEFAULTS):raise ValueError('unknown hold configuration')
        self.cfg=dict(DEFAULTS,**config)
        for key,value in self.cfg.items():
            if not number(value) or (value<0 if key=='safety_margin' else value<=0):raise ValueError('invalid hold parameter '+key)
        if self.cfg['neighbor_range']<=2*self.cfg['robot_radius']+self.cfg['safety_margin']:
            raise ValueError('neighbor_range must exceed required pair separation')
        self.target=next(r['pose'][:] for r in scene['robots'] if r['name']==name)
        self.name=name;self.bounds=scene['bounds'];self.obstacles=[ConvexObstacle(r['vertices']) for r in scene['regions']]
        self.speed=min(self.cfg['max_speed'],scene['planning']['transit_speed'])
        self.reset()
    def reset(self):
        self.stable=0;self.last_z=None;self.last_yaw=None
    def update(self,pose,velocity,neighbors,dt):
        if len(pose)!=4 or len(velocity)!=2 or not all(map(number,[*pose,*velocity,dt])) or dt<=0:
            raise ValueError('finite pose, planar velocity and positive dt required')
        for n in neighbors:
            if (not isinstance(n,dict) or not isinstance(n.get('name'),str)
                or len(n.get('position',()))!=2 or len(n.get('velocity',()))!=2
                or not all(map(number,[*n['position'],*n['velocity']]))):raise ValueError('invalid neighbor')
        cfg=self.cfg;xy=pose[:2];dx=self.target[0]-pose[0];dy=self.target[1]-pose[1];distance=math.hypot(dx,dy)
        speed=min(self.speed,distance*cfg['position_gain'])
        scale=min(1/dt,speed/distance) if distance else 0.
        def admissible(v):
            q=[xy[0]+dt*v[0],xy[1]+dt*v[1]]
            return inside(q,self.bounds) and all(o.intersects(self.target,self.target) or not o.intersects(xy,q) for o in self.obstacles)
        vx,vy=safe_velocity(self.name,xy,velocity,[dx*scale,dy*scale],neighbors,dt,cfg,admissible)
        dz=self.target[2]-pose[2];angle=wrap(self.target[3]-pose[3])
        z_speed=math.inf if self.last_z is None else (pose[2]-self.last_z)/dt
        yaw_speed=math.inf if self.last_yaw is None else wrap(pose[3]-self.last_yaw)/dt
        self.last_z=pose[2];self.last_yaw=pose[3]
        settled=(distance<=cfg['position_tolerance'] and abs(dz)<=cfg['depth_tolerance']
                 and abs(angle)<=cfg['yaw_tolerance'] and math.hypot(*velocity,z_speed)<.08
                 and abs(yaw_speed)<.08 and math.hypot(vx,vy)<.08)
        self.stable=self.stable+1 if settled else 0
        return dict(ready=self.stable>=3,velocity=[vx,vy,clipped(dz*cfg['depth_gain'],cfg['max_vertical_speed']),
                                                 clipped(angle*cfg['yaw_gain'],cfg['max_yaw_rate'])])
