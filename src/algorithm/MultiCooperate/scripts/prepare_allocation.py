#!/usr/bin/env python3
"""Leader preparation prerequisite; runs before world/communication startup timers."""
import argparse
import json
import os
from pathlib import Path
import sys
from tempfile import NamedTemporaryFile

import yaml

from multi_cooperate.allocation.planner import allocate
from multi_cooperate.allocation.problem import AllocationProblem
from multi_cooperate.allocation.scene_adapter import build_problem, validate_task
from multi_cooperate.scene.communication import prepare_shared_scene, prepare_communication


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


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('config', 'mission', 'allocation', 'task', 'aquaflow', 'output'):
        parser.add_argument('--' + name, required=True)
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
        scene = prepare_shared_scene(args.config, args.output)
        output = Path(args.output)
        cache_path = output / 'allocation_costs.json'
        # Bump version whenever the nominal cost construction changes.
        cache_key = dict(version=1, scene_id=scene['scene_id'], task=task)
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
        fixed = read(args.mission) if config['method'] == 'fixed' else None
        result = allocate(scene, task, config, fixed, problem)
        result['allocation_config'] = config
        mission_path = output / 'leader_mission.yaml'
        atomic_text(output / 'allocation_result.json', json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False))
        atomic_text(mission_path, yaml.safe_dump(result['mission'], sort_keys=False, allow_unicode=True))
        catalog_id = prepare_communication(
            args.config, mission_path, args.aquaflow, output, led_illuminance=args.led_illuminance,
            exposure_ev=args.exposure_ev, dynamic=args.dynamic, trial_seed=args.trial_seed, trial_id=args.trial_id)
        print('[allocation] ready method=%s backend=%s rounds=%d expected_report_s=%.3f; mission=%s' % (
            result['method'], result['backend'], result['best_K'], result['objective_s'], mission_path), file=sys.stderr, flush=True)
        print(catalog_id)  # roslaunch param command captures stdout, logs belong on stderr.
        return 0
    except (ValueError, KeyError, TypeError, OSError, RuntimeError) as error:
        print('[allocation] failed: ' + str(error), file=sys.stderr, flush=True)
        return 1


if __name__ == '__main__':
    sys.exit(main())
