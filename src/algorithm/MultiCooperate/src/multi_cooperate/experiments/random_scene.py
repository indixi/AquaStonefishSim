"""Fresh full-launch experiments; communication retries never call this module."""
from pathlib import Path
import secrets

import yaml

from multi_cooperate.scene.generator import generate_scene
from multi_cooperate.scene.storage import scene_id, validate_scene
from multi_cooperate.rendezvous.candidates import footprint, generate_candidates
from .trial import sample_trial


def create_experiment(config_dir, options, trial_id='1'):
    if not isinstance(options, dict) or set(options) != {'randomize_on_launch', 'region_count', 'scene_seed', 'target_seed', 'rendezvous'}:
        raise ValueError('invalid experiment configuration keys')
    if type(options['randomize_on_launch']) is not bool:
        raise ValueError('randomize_on_launch must be boolean')
    if type(options['region_count']) is not int or not 1 <= options['region_count'] <= 31:
        raise ValueError('region_count must be in 1..31')
    if any(type(options[k]) is not int or options[k] < 0 for k in ('scene_seed', 'target_seed')):
        raise ValueError('nonnegative integer experiment seeds required')
    candidates = options['rendezvous']
    if not isinstance(candidates, dict) or set(candidates) != {'count', 'grid_spacing', 'clearance'}:
        raise ValueError('invalid rendezvous generation options')
    scene_seed, target_seed = options['scene_seed'], options['target_seed']
    if options['randomize_on_launch']:
        scene_seed, target_seed = secrets.randbits(63), secrets.randbits(63)
    read = lambda name: yaml.safe_load((Path(config_dir)/(name+'.yaml')).read_text(encoding='utf-8'))
    generation, robots, docks, planning = [read(n) for n in ('scene', 'robots', 'rendezvous', 'planning')]
    generation = dict(generation, region_count=options['region_count'], seed=scene_seed)
    clearance = candidates['clearance']
    if type(clearance) not in (float, int) or clearance <= 0:
        raise ValueError('positive rendezvous clearance required')
    # Keep search regions away from initial stations and optical sight lines.
    reserved = [footprint({r['name']: r['pose'] for r in robots}, clearance)]
    reserved.extend(footprint(d['poses'], clearance) for d in docks)
    scene = generate_scene(generation, robots, docks, planning, reserved=reserved)
    scene['rendezvous'] = generate_candidates(scene, **candidates)
    scene['scene_id'] = scene_id(scene)
    validate_scene(scene)
    trial = sample_trial(scene, target_seed, str(trial_id))
    metadata = dict(randomize_on_launch=options['randomize_on_launch'], scene_id=scene['scene_id'],
                    scene_seed=scene_seed, target_seed=target_seed, trial_id=str(trial_id), options=options)
    return scene, trial, metadata
