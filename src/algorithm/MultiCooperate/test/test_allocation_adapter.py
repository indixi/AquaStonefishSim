import copy
import unittest

from test_allocation import fixture
from multi_cooperate.allocation.scene_adapter import build_problem
from multi_cooperate.allocation.planner import allocate
from multi_cooperate.planning.local import plan_robot


class AdapterTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.scene, cls.mission = fixture()
        cls.problem = build_problem(cls.scene, {'detection_probability': 1., 'report_communication_s': 12.})

    def test_cost_matches_local_execution_for_ordered_visits_and_empty_task(self):
        p = self.problem
        for name in p.robots:
            robot = p.robots.index(name)
            for visits in ([], [{'region_id': 1, 'mode': 2}, {'region_id': 3, 'mode': 4}]):
                decision = dict(round_id=1, rendezvous_id=1, visits=visits)
                local = plan_robot(self.scene, name, decision)
                route = [p.nodes.index((v['region_id'], v['mode'])) for v in visits]
                cost = p.empty['initial']['1'][robot]
                if route:
                    cost = p.starts['initial'][robot][route[0]] + p.ends['1'][robot][route[-1]]
                    cost += sum(p.coverage[n] for n in route)
                    cost += sum(p.transfers[a][b] for a, b in zip(route, route[1:]))
                self.assertAlmostEqual(cost, local['total_time'])

    def test_fixed_and_exact_produce_same_contract_and_do_not_mutate_scene(self):
        before = copy.deepcopy(self.scene)
        task = {'detection_probability': 1., 'report_communication_s': 12.}
        fixed = allocate(self.scene, task, {'method': 'fixed'}, self.mission, self.problem)
        self.assertEqual(fixed['mission'], self.mission)
        exact = allocate(self.scene, task, {'method': 'exact', 'exact': {'backend': 'dag'}}, problem=self.problem)
        self.assertEqual(set(exact['mission']), {'rounds'})
        self.assertEqual(self.scene, before)

    def test_invalid_task_options_are_rejected(self):
        for task in ({'detection_probability': 2, 'report_communication_s': 12},
                     {'detection_probability': 1, 'report_communication_s': -1}):
            with self.assertRaises(ValueError):
                build_problem(self.scene, task)

    def test_optimized_mission_completes_existing_multi_round_pipeline(self):
        from multi_cooperate.communication.pipeline import LeaderPipeline, PipelineEndpoint
        from multi_cooperate.task_encoding.catalog import build_catalog
        from multi_cooperate.task_encoding.codec import TaskCodec
        task = {'detection_probability': 1., 'report_communication_s': 12.}
        mission = allocate(self.scene, task, {'method': 'exact', 'exact': {'backend': 'dag', 'rounds': 3}},
                           problem=self.problem)['mission']
        codec = TaskCodec(build_catalog(self.scene, mission), self.scene)
        endpoints = {i: PipelineEndpoint(codec.for_robot(name), lambda decision: None)
                     for name, i in codec.catalog['addresses'].items()}
        leader = LeaderPipeline(self.scene, mission, codec, endpoints[1])
        executed = []
        for step in range(300):
            now = step * .1
            leader.tick(now, True)
            for request in leader.drain_requests():
                peer = endpoints[request['peer_id']]
                if request['operation'] == 'READ':
                    event, bits = 'READ_COMPLETED', peer.result_bits()
                else:
                    ack = peer.receive(request['bits'])
                    event, bits = ('WRITE_CONFIRMED' if ack else 'SEND_COMPLETED'), ''
                leader.on_event(event, request['request_id'], request['peer_id'], bits, now=now)
            for node in endpoints.values():
                for action in node.drain_actions():
                    if action['kind'] == 'execute':
                        decision = action['decision']
                        executed.append((node.codec.robot_name, decision['round_id']))
                        self.assertEqual(decision['visits'], mission['rounds'][decision['round_id']-1]['assignments'][node.codec.robot_name])
                        node.observe_execution(decision['round_id'], True, False)
            if leader.phase in ('complete', 'failed'):
                break
        self.assertEqual(leader.phase, 'complete', leader.error)
        self.assertEqual(len(executed), 9)
        self.assertEqual(len(leader.history), 3)
