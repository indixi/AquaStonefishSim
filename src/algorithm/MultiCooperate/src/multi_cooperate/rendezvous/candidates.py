"""Scene-owned candidate formations; allocation chooses their shared IDs."""
from copy import deepcopy
import math

from multi_cooperate.regions.geometry import inside, separation, number
from multi_cooperate.planning.transit import route_transit


def footprint(poses, clearance):
    xs = [p[0] for p in poses.values()]
    ys = [p[1] for p in poses.values()]
    left, right = min(xs)-clearance, max(xs)+clearance
    bottom, top = min(ys)-clearance, max(ys)+clearance
    return [[left, bottom], [right, bottom], [right, top], [left, top]]


def generate_candidates(scene, count, grid_spacing, clearance):
    if type(count) is not int or count < len(scene['rendezvous']):
        raise ValueError('candidate count must include all configured rendezvous')
    if any(not number(v) or v <= 0 for v in (grid_spacing, clearance)):
        raise ValueError('positive candidate spacing and clearance required')
    docks = deepcopy(scene['rendezvous'])
    leader = next(r['name'] for r in scene['robots'] if r['role'] == 'leader')
    template = docks[0]['poses']
    origin = template[leader]
    bounds = scene['bounds']
    def clear(poses):
        box = footprint(poses, clearance)
        return all(inside(p, bounds) for p in box) and all(separation(box, r['vertices']) > 1e-8 for r in scene['regions'])
    if not all(clear(d['poses']) for d in docks):
        raise ValueError('configured rendezvous footprint is outside map or intersects a search region')
    def grid(step):
        pool = []
        for ix in range(int((bounds[1]-bounds[0])/step)+1):
            for iy in range(int((bounds[3]-bounds[2])/step)+1):
                x, y = bounds[0]+ix*step, bounds[2]+iy*step
                poses = {name: [p[0]+x-origin[0], p[1]+y-origin[1], p[2], p[3]] for name, p in template.items()}
                if clear(poses):
                    pool.append(poses)
        return pool
    step = grid_spacing
    pool = grid(step)
    while len(docks) < count:
        if not pool:
            if step <= scene['planning']['resolution']:
                raise ValueError('not enough feasible rendezvous candidates; reduce count or region sizes')
            step = max(scene['planning']['resolution'], step/2.)
            pool = grid(step)
            continue
        # Spread the finite candidates across the scene; this is not the allocator.
        index = max(range(len(pool)), key=lambda i: min(math.dist(pool[i][leader][:2], d['poses'][leader][:2]) for d in docks))
        poses = pool.pop(index)
        if min(math.dist(poses[leader][:2], d['poses'][leader][:2]) for d in docks) < grid_spacing*.5:
            continue
        try:
            for robot in scene['robots']:
                route_transit(robot['pose'][:2], poses[robot['name']][:2], scene['regions'], bounds, scene['planning']['resolution'])
        except ValueError:
            continue
        docks.append(dict(id=max(d['id'] for d in docks)+1, poses=poses))
    return docks
