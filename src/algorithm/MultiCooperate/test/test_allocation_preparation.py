"""Preparation runs before ROS timers and emits only existing task decisions."""
import importlib.util
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import yaml

PACKAGE = Path(__file__).resolve().parents[1]
AQUAFLOW = PACKAGE.parents[1] / 'aquaflow_stonefish'
SPEC = importlib.util.spec_from_file_location('prepare_allocation', PACKAGE / 'scripts/prepare_allocation.py')


class PreparationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.module = importlib.util.module_from_spec(SPEC)
        SPEC.loader.exec_module(cls.module)

    def test_cached_problem_and_full_scene_preparation(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)
            options = path / 'allocation.yaml'
            options.write_text('method: exact\nexact: {backend: dag, rounds: all}\n')
            argv = ['--config', str(PACKAGE / 'config/communication'), '--mission', str(PACKAGE / 'config/mission.yaml'),
                    '--allocation', str(options), '--task', str(PACKAGE / 'config/search_task.yaml'),
                    '--aquaflow', str(AQUAFLOW), '--output', str(path), '--dynamic']
            self.assertEqual(self.module.main(argv), 0)
            mission = yaml.safe_load((path / 'leader_mission.yaml').read_text())
            report = json.loads((path / 'allocation_result.json').read_text())
            scene = json.loads((path / 'shared_scene.json').read_text())
            self.assertEqual(report['mission'], mission)
            self.assertEqual(report['scene_id'], scene['scene_id'])
            self.assertEqual(report['assumptions']['report_communication_s'], 12.)
            self.assertNotIn('target_region_id', json.dumps(report))
            self.assertTrue((path / 'task_communication.scn').exists())
            self.assertTrue((path / 'trial.json').exists())
            with patch.object(self.module, 'build_problem', side_effect=AssertionError('cache missed')):
                self.assertEqual(self.module.main(argv), 0)
            task = path / 'task.yaml'
            task.write_text('detection_probability: 1.0\nreport_communication_s: 13.0\n')
            argv[argv.index('--task') + 1] = str(task)
            with patch.object(self.module, 'build_problem', wraps=self.module.build_problem) as builder:
                self.assertEqual(self.module.main(argv), 0)
                builder.assert_called_once()

    def test_model_detection_assumption_must_match_live_evaluator(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)
            task = path / 'task.yaml'
            task.write_text('detection_probability: 0.8\nreport_communication_s: 12\n')
            argv = ['--config', str(PACKAGE / 'config/communication'), '--mission', str(PACKAGE / 'config/mission.yaml'),
                    '--allocation', str(PACKAGE / 'config/allocation.yaml'), '--task', str(task),
                    '--aquaflow', str(AQUAFLOW), '--output', str(path), '--dynamic']
            self.assertEqual(self.module.main(argv), 1)
            self.assertFalse((path / 'leader_mission.yaml').exists())

    def test_random_profile_replaces_all_scene_bound_files_only_after_success(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)
            options = path/'allocation.yaml'
            options.write_text('method: exact\nexact: {backend: dag, rounds: 1}\n')
            profile = path/'experiment.yaml'
            profile.write_text('randomize_on_launch: true\nregion_count: 3\nscene_seed: 42\ntarget_seed: 100\nrendezvous: {count: 2, grid_spacing: 2.0, clearance: 0.45}\n')
            argv = ['--config', str(PACKAGE/'config/communication'), '--mission', str(PACKAGE/'config/mission.yaml'),
                    '--allocation', str(options), '--task', str(PACKAGE/'config/search_task.yaml'),
                    '--experiment', str(profile), '--aquaflow', str(AQUAFLOW), '--output', str(path), '--dynamic']
            ids = []
            with patch('multi_cooperate.experiments.random_scene.secrets.randbits', side_effect=[101,201,102,202,103,203]):
                for _ in range(2):
                    self.assertEqual(self.module.main(argv), 0)
                    scene = json.loads((path/'shared_scene.json').read_text())
                    ids.append(scene['scene_id'])
                    for name in ('task_catalog.json', 'trial.json', 'allocation_result.json', 'experiment.json'):
                        self.assertEqual(json.loads((path/name).read_text())['scene_id'], scene['scene_id'])
                before = {p.name: p.read_bytes() for p in path.iterdir() if p.is_file()}
                with patch.object(self.module, 'allocate', side_effect=RuntimeError('solver failed')):
                    self.assertEqual(self.module.main(argv), 1)
                after = {p.name: p.read_bytes() for p in path.iterdir() if p.is_file()}
                self.assertEqual(before, after)
            self.assertNotEqual(ids[0], ids[1])
