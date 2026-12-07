"""Only this boundary knows the project's scene schema and robot berths."""
import math

from multi_cooperate.scene.storage import validate_scene
from .costs import SceneCosts
from .problem import AllocationProblem


def validate_task(task):
    if not isinstance(task, dict) or set(task) != {'detection_probability', 'report_communication_s'}:
        raise ValueError('search task requires detection_probability and report_communication_s')
    if any(type(v) not in (int, float) or not math.isfinite(v) for v in task.values()):
        raise ValueError('finite numeric task parameters required')
    if not 0 <= task['detection_probability'] <= 1 or task['report_communication_s'] < 0:
        raise ValueError('invalid detection probability or report time')


def build_problem(scene, task):
    validate_scene(scene)
    validate_task(task)
    robots = tuple(r['name'] for r in scene['robots'])
    regions = sorted(scene['regions'], key=lambda r: r['id'])
    docks = sorted(scene['rendezvous'], key=lambda d: d['id'])
    meetings = tuple(str(d['id']) for d in docks)
    poses = {'initial': {r['name']: r['pose'] for r in scene['robots']}}
    poses.update({str(d['id']): d['poses'] for d in docks})
    costs = SceneCosts(scene)
    nodes = tuple((r['id'], mode) for r in regions for mode in (1, 2, 3, 4))
    modes = [costs.mode(r, mode) for r in regions for mode in (1, 2, 3, 4)]
    return AllocationProblem(
        scene_id=scene['scene_id'], robots=robots, regions=tuple(r['id'] for r in regions),
        probabilities=tuple(r['probability'] for r in regions), nodes=nodes,
        coverage=tuple(m['time'] for m in modes), meetings=meetings,
        detection_probability=task['detection_probability'], report_s=task['report_communication_s'],
        starts={p: [[costs.transfer(positions[name], m['entry']) for m in modes] for name in robots]
                for p, positions in poses.items()},
        ends={g: [[costs.transfer(m['exit'], poses[g][name]) for m in modes] for name in robots] for g in meetings},
        transfers=[[costs.transfer(a['exit'], b['entry']) for b in modes] for a in modes],
        empty={p: {g: [costs.transfer(positions[name], poses[g][name]) for name in robots] for g in meetings}
               for p, positions in poses.items()}).validate()
