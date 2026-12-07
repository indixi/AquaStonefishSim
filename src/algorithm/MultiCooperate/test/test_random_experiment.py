import copy
from pathlib import Path
import unittest
from unittest.mock import patch

import yaml

from multi_cooperate.experiments.random_scene import create_experiment
from multi_cooperate.experiments.trial import sample_trial
from multi_cooperate.regions.geometry import separation, inside
from multi_cooperate.rendezvous.candidates import footprint

PACKAGE = Path(__file__).resolve().parents[1]


class RandomExperimentTests(unittest.TestCase):
    def options(self):
        return dict(randomize_on_launch=True, region_count=10, scene_seed=42, target_seed=100,
                    rendezvous=dict(count=3, grid_spacing=2., clearance=.45))

    def test_random_runs_have_ten_new_regions_probabilities_and_recorded_seeds(self):
        with patch('multi_cooperate.experiments.random_scene.secrets.randbits', side_effect=[101, 201, 102, 202]):
            a, trial_a, meta_a = create_experiment(PACKAGE/'config/communication', self.options())
            b, trial_b, meta_b = create_experiment(PACKAGE/'config/communication', self.options())
        self.assertEqual(len(a['regions']), 10)
        self.assertEqual(len(b['regions']), 10)
        self.assertNotEqual(a['scene_id'], b['scene_id'])
        self.assertNotEqual([r['probability'] for r in a['regions']], [r['probability'] for r in b['regions']])
        self.assertAlmostEqual(sum(r['probability'] for r in a['regions']), 1.)
        self.assertEqual(trial_a, sample_trial(a, meta_a['target_seed'], meta_a['trial_id']))
        self.assertEqual(meta_b['scene_seed'], 102)
        self.assertNotIn('target_region_id', str(a))

    def test_reproducible_mode_and_candidate_formations(self):
        options = self.options()
        options['randomize_on_launch'] = False
        a, trial, metadata = create_experiment(PACKAGE/'config/communication', options)
        b, other_trial, _ = create_experiment(PACKAGE/'config/communication', options)
        self.assertEqual(a, b)
        self.assertEqual(trial, other_trial)
        self.assertEqual(len(a['rendezvous']), 3)
        self.assertTrue(any(d['poses']['leader'][:2] != a['robots'][0]['pose'][:2] for d in a['rendezvous']))
        for dock in a['rendezvous']:
            box = footprint(dock['poses'], .45)
            self.assertTrue(all(inside(p, a['bounds']) for p in box))
            self.assertTrue(all(separation(box, r['vertices']) > 0 for r in a['regions']))
            for name, pose in dock['poses'].items():
                original = a['rendezvous'][0]['poses'][name]
                self.assertEqual(pose[2:], original[2:])
                self.assertAlmostEqual(pose[0]-dock['poses']['leader'][0], original[0]-a['rendezvous'][0]['poses']['leader'][0])
                self.assertAlmostEqual(pose[1]-dock['poses']['leader'][1], original[1]-a['rendezvous'][0]['poses']['leader'][1])

    def test_target_sampling_follows_region_probabilities(self):
        options = self.options()
        options['randomize_on_launch'] = False
        scene, _, _ = create_experiment(PACKAGE/'config/communication', options)
        counts = {r['id']: 0 for r in scene['regions']}
        for seed in range(2000):
            counts[sample_trial(scene, seed, str(seed))['target_region_id']] += 1
        for region in scene['regions']:
            self.assertAlmostEqual(counts[region['id']]/2000., region['probability'], delta=.03)

    def test_invalid_random_configuration_rejected(self):
        for key, value in [('randomize_on_launch', 'true'), ('region_count', 0), ('scene_seed', True)]:
            config = copy.deepcopy(self.options())
            config[key] = value
            with self.assertRaises(ValueError):
                create_experiment(PACKAGE/'config/communication', config)

    def test_found_target_is_reported_at_round_end_then_remaining_rounds_cancel(self):
        from multi_cooperate.allocation.planner import allocate
        from multi_cooperate.communication.pipeline import LeaderPipeline, PipelineEndpoint
        from multi_cooperate.task_encoding.catalog import build_catalog
        from multi_cooperate.task_encoding.codec import TaskCodec
        options = self.options()
        options.update(randomize_on_launch=False, region_count=3)
        options['rendezvous']['count'] = 2
        scene, _, _ = create_experiment(PACKAGE/'config/communication', options)
        mission = allocate(scene, dict(detection_probability=1.,report_communication_s=12.),
                           dict(method='exact',exact=dict(backend='dag',rounds=3)))['mission']
        codec = TaskCodec(build_catalog(scene, mission), scene)
        for target in (1, 2, 3):
            expected_round = next(row['id'] for row in mission['rounds']
                                  if any(v['region_id']==target for vs in row['assignments'].values() for v in vs))
            endpoints = {i: PipelineEndpoint(codec.for_robot(name), lambda decision: None)
                         for name, i in codec.catalog['addresses'].items()}
            leader = LeaderPipeline(scene, mission, codec, endpoints[1])
            for step in range(500):
                now = step*.1
                leader.tick(now, True)
                for req in leader.drain_requests():
                    peer = endpoints[req['peer_id']]
                    if req['operation']=='READ':
                        event, bits = 'READ_COMPLETED', peer.result_bits()
                    else:
                        ack = peer.receive(req['bits'])
                        event, bits = ('WRITE_CONFIRMED' if ack else 'SEND_COMPLETED'), ''
                    leader.on_event(event,req['request_id'],req['peer_id'],bits,now=now)
                for endpoint in endpoints.values():
                    for action in endpoint.drain_actions():
                        if action['kind']=='execute':
                            found = any(v['region_id']==target for v in action['decision']['visits'])
                            endpoint.observe_execution(action['decision']['round_id'],False,found,found_regions=[target] if found else [])
                            self.assertIsNone(endpoint.result_bits())
                            endpoint.observe_execution(action['decision']['round_id'],True,found,found_regions=[target] if found else [])
                if leader.phase in ('complete','failed'):
                    break
            self.assertEqual(leader.phase,'complete',leader.error)
            self.assertTrue(leader.found)
            self.assertEqual(len(leader.history),expected_round)
            self.assertTrue(all(n.phase=='complete' for n in endpoints.values()))
