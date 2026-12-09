"""Leader-only method selection and common validation; no transport changes."""
from multi_cooperate.allocation.fixed import validate_mission
from multi_cooperate.task_encoding.catalog import build_catalog
from multi_cooperate.task_encoding.codec import TaskCodec
from .scene_adapter import build_problem, validate_task


def validate_dispatch(scene, mission):
    validate_mission(scene, mission)
    catalog = build_catalog(scene, mission)
    for name in catalog['addresses']:
        plan=[dict(round_id=row['id'],rendezvous_id=row['rendezvous_id'],visits=row['assignments'][name])
              for row in mission['rounds']]
        TaskCodec(catalog,scene,name).encode_plan(plan)
    for row in mission['rounds']:
        for name, visits in row['assignments'].items():
            bits = TaskCodec(catalog, scene, name).encode_task(dict(
                round_id=row['id'], rendezvous_id=row['rendezvous_id'], visits=visits))
            if len(bits) > 255:
                raise ValueError('whole task exceeds 255-bit optical payload')


def allocate(scene, task, config, fixed_mission=None, problem=None, progress=None):
    validate_task(task)
    if not isinstance(config, dict) or set(config) - {'method', 'exact'}:
        raise ValueError('unknown allocation configuration')
    method = config.get('method')
    if method not in ('fixed', 'exact'):
        raise ValueError('allocation method must be fixed or exact')
    if method == 'fixed':
        validate_dispatch(scene, fixed_mission)
    problem = build_problem(scene, task) if problem is None else problem.validate()
    if (problem.scene_id != scene['scene_id'] or problem.detection_probability != task['detection_probability']
            or problem.report_s != task['report_communication_s']):
        raise ValueError('cached problem belongs to another scene or task')
    if method == 'fixed':
        from .algorithms.fixed import solve
        result = solve(problem, fixed_mission)
    else:
        from .algorithms.exact.solver import solve
        result = solve(problem, config.get('exact', {}), progress=progress)
    validate_dispatch(scene, result['mission'])
    result['scene_id'] = scene['scene_id']
    result['assumptions'] = dict(task)
    return result
