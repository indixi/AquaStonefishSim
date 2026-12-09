#!/usr/bin/env python3
"""Leader preparation prerequisite; runs before world/communication startup timers."""
import argparse
import copy
import json
import os
from pathlib import Path
import sys
import shutil
from tempfile import NamedTemporaryFile, TemporaryDirectory

import yaml

from multi_cooperate.allocation.planner import allocate
from multi_cooperate.allocation.problem import AllocationProblem
from multi_cooperate.allocation.scene_adapter import build_problem, validate_task
from multi_cooperate.scene.communication import prepare_shared_scene, prepare_communication
from multi_cooperate.scene.storage import save_scene
from multi_cooperate.experiments.random_scene import create_experiment


def atomic_text(path, text):
    path = Path(path)
    with NamedTemporaryFile(mode='w', encoding='utf-8', dir=str(path.parent), delete=False) as stream:
        temporary = stream.name
        stream.write(text)
    try:
        os.replace(temporary, str(path))
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)


def prepare(args, config, task):
    scene = prepare_shared_scene(args.config, args.output)
    output = Path(args.output)
    cache_path = output / 'allocation_costs.json'
    cache_key = dict(version=2, scene_id=scene['scene_id'], task=task)
    problem = None
    if cache_path.exists():
        cache = json.loads(cache_path.read_text(encoding='utf-8'))
        if cache.get('key') == cache_key:
            problem = AllocationProblem.from_dict(cache['problem'])
    print('[allocation] preparing method=%s scene=%s costs=%s' % (
        config['method'], scene['scene_id'], 'cached' if problem else 'building'), file=sys.stderr, flush=True)
    if problem is None:
        problem = build_problem(scene, task)
        atomic_text(cache_path, json.dumps(dict(key=cache_key, problem=problem.to_dict()), indent=2, allow_nan=False))
    fixed = yaml.safe_load(Path(args.mission).read_text(encoding='utf-8')) if config['method'] == 'fixed' else None
    result = allocate(scene, task, config, fixed, problem,
                      progress=lambda message: print('[allocation] '+message, file=sys.stderr, flush=True))
    result['allocation_config'] = config
    mission_path = output / 'leader_mission.yaml'
    atomic_text(output / 'allocation_result.json', json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False))
    atomic_text(mission_path, yaml.safe_dump(result['mission'], sort_keys=False, allow_unicode=True))
    catalog_id = prepare_communication(
        args.config, mission_path, args.aquaflow, output, led_illuminance=args.led_illuminance,
        exposure_ev=args.exposure_ev, dynamic=args.dynamic, trial_seed=args.trial_seed, trial_id=args.trial_id)
    return catalog_id, result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('config', 'mission', 'allocation', 'task', 'aquaflow', 'output'):
        parser.add_argument('--' + name, required=True)
    parser.add_argument('--experiment', help='optional full-launch random/reproducible experiment profile')
    parser.add_argument('--dynamic', action='store_true')
    parser.add_argument('--trial-seed', type=int, default=100)
    parser.add_argument('--trial-id', default='1')
    parser.add_argument('--led-illuminance', type=float, default=750.)
    parser.add_argument('--exposure-ev', type=float, default=-2.)
    args = parser.parse_args(argv)
    try:
        read = lambda p: yaml.safe_load(Path(p).read_text(encoding='utf-8'))
        config, task = read(args.allocation), read(args.task)
        validate_task(task)
        if args.dynamic and task['detection_probability'] != 1.:
            raise ValueError('current live evaluator requires detection_probability: 1.0')
        if not isinstance(config, dict) or config.get('method') not in ('fixed', 'exact'):
            raise ValueError('allocation method must be fixed or exact')
        output = Path(args.output)
        output.mkdir(parents=True, exist_ok=True)
        if args.experiment:
            scene, trial, metadata = create_experiment(args.config, read(args.experiment), args.trial_id)
            print('[experiment] random=%s regions=%d candidates=%d scene_seed=%d target_seed=%d' % (
                metadata['randomize_on_launch'], len(scene['regions']), len(scene['rendezvous']),
                metadata['scene_seed'], metadata['target_seed']), file=sys.stderr, flush=True)
            # Prepare a complete, validated snapshot. A failed solver must not
            # leave a new scene paired with an old catalog/target/mission.
            with TemporaryDirectory(prefix='.preparing-', dir=str(output.resolve())) as directory:
                stage = Path(directory)
                if stage.resolve().parent != output.resolve():
                    raise ValueError('temporary experiment escaped output directory')
                save_scene(scene, stage/'shared_scene.json')
                if args.dynamic:
                    atomic_text(stage/'trial.json', json.dumps(trial, indent=2))
                if (output/'allocation_costs.json').exists():
                    shutil.copyfile(output/'allocation_costs.json', stage/'allocation_costs.json')
                staged_args = copy.copy(args)
                staged_args.output = str(stage)
                catalog_id, result = prepare(staged_args, config, task)
                atomic_text(stage/'experiment.json', json.dumps(metadata, indent=2))
                for name in ('shared_scene.json', 'task_catalog.json', 'trial.json', 'task_communication.scn',
                             'allocation_costs.json', 'allocation_result.json', 'leader_mission.yaml', 'experiment.json'):
                    if (stage/name).exists():
                        os.replace(str(stage/name), str(output/name))
        else:
            catalog_id, result = prepare(args, config, task)
        mission_path = output/'leader_mission.yaml'
        print('[allocation] ready method=%s backend=%s rounds=%d expected_report_s=%.3f; mission=%s' % (
            result['method'], result['backend'], result['best_K'], result['objective_s'], mission_path), file=sys.stderr, flush=True)
        print(catalog_id)  # roslaunch param command captures stdout, logs belong on stderr.
        return 0
    except (ValueError, KeyError, TypeError, OSError, RuntimeError) as error:
        print('[allocation] failed: ' + str(error), file=sys.stderr, flush=True)
        return 1


if __name__ == '__main__':
    sys.exit(main())
