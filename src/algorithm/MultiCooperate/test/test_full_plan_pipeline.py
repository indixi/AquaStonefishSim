"""Complete plans travel once; later optical commands select cached rounds."""
import copy
import unittest

from test_allocation import fixture
from multi_cooperate.task_encoding.catalog import build_catalog
from multi_cooperate.task_encoding.codec import TaskCodec
from multi_cooperate.communication.pipeline import PipelineEndpoint, LeaderPipeline, encode_start


class FullPlanPipelineTests(unittest.TestCase):
    def setup_system(self):
        scene, mission = fixture()
        codec = TaskCodec(build_catalog(scene, mission), scene)
        prepared = []
        nodes = {i: PipelineEndpoint(codec.for_robot(n), lambda d, n=n: prepared.append((n, copy.deepcopy(d))))
                 for n, i in codec.catalog['addresses'].items()}
        plans = {n: [dict(round_id=r['id'], rendezvous_id=r['rendezvous_id'], visits=r['assignments'][n])
                     for r in mission['rounds']] for n in codec.catalog['addresses']}
        return scene, mission, codec, nodes, prepared, plans

    def test_full_plan_roundtrip_and_wrong_recipient(self):
        _, _, codec, _, _, plans = self.setup_system()
        receiver = codec.for_robot('follower_1')
        bits = receiver.encode_plan(plans['follower_1'])
        self.assertEqual(receiver.decode_plan(bits), plans['follower_1'])
        with self.assertRaises(ValueError): codec.for_robot('follower_2').decode_plan(bits)
        with self.assertRaises(ValueError): receiver.decode_plan(bits[:-1])
        with self.assertRaises(ValueError): receiver.decode_plan(bits+'0')
        bad = copy.deepcopy(plans['follower_1']); bad[1]['round_id'] = 3
        with self.assertRaises(ValueError): receiver.encode_plan(bad)
        self.assertEqual(receiver.encode_activate(2), '0000010')

    def test_cache_retries_and_round_activation_never_start_motion(self):
        _, _, codec, nodes, prepared, plans = self.setup_system()
        node = nodes[2]; codec = codec.for_robot('follower_1')
        bits = codec.encode_plan(plans['follower_1'])
        self.assertTrue(node.receive(bits)); self.assertTrue(node.receive(bits))
        self.assertEqual(node.plan, plans['follower_1'])
        self.assertEqual(len(prepared), 1)
        self.assertEqual(node.drain_actions(), [])
        with self.assertRaises(ValueError): node.receive(codec.encode_activate(2))
        node.receive(encode_start(1)); node.drain_actions()
        node.observe_execution(1, True)
        with self.assertRaises(ValueError): node.receive(codec.encode_activate(3))
        self.assertTrue(node.receive(codec.encode_activate(2)))
        self.assertTrue(node.receive(codec.encode_activate(2)))
        self.assertEqual(len(prepared), 2)
        self.assertEqual(node.task.decision, plans['follower_1'][1])
        self.assertEqual(node.drain_actions(), [])
        self.assertIsNone(node.result_bits())
        node.observe_execution(1, True)  # Old berth status cannot complete round 2.
        self.assertEqual(node.phase, 'armed')
        node.receive(encode_start(2)); node.receive(encode_start(2))
        self.assertEqual(len(node.drain_actions()), 1)
        with self.assertRaises(ValueError): node.receive(codec.encode_activate(1))
        altered = copy.deepcopy(plans['follower_1']); altered[1]['visits'][0]['mode'] = altered[1]['visits'][0]['mode'] % 4 + 1
        with self.assertRaises(ValueError): node.receive(codec.encode_plan(altered))

    def test_complete_plan_preserves_empty_visits_and_checks_wire_capacity(self):
        _, _, codec, _, _, _ = self.setup_system()
        plan=[dict(round_id=1,rendezvous_id=1,visits=[]),
              dict(round_id=2,rendezvous_id=1,visits=[dict(region_id=2,mode=4)])]
        self.assertEqual(codec.decode_plan(codec.encode_plan(plan)),plan)
        too_large=[dict(round_id=i,rendezvous_id=1,
                        visits=[dict(region_id=j,mode=1) for j in range(1,7)]) for i in range(1,32)]
        with self.assertRaisesRegex(ValueError,'255'):codec.encode_plan(too_large)

    def test_activation_keeps_current_berth_until_actual_return(self):
        from multi_cooperate.scene.storage import scene_id
        scene,mission,_,_,_,plans=self.setup_system()
        dock=copy.deepcopy(scene['rendezvous'][0]);dock['id']=2
        for pose in dock['poses'].values():pose[0]+=1.
        scene['rendezvous'].append(dock);scene['scene_id']=scene_id(scene)
        codec=TaskCodec(build_catalog(scene),scene,'follower_1')
        plan=plans['follower_1'];plan[0]['rendezvous_id']=2
        node=PipelineEndpoint(codec,lambda d:None)
        node.receive(codec.encode_plan(plan));self.assertIsNone(node.docked_rendezvous_id)
        node.receive(encode_start(1));node.observe_execution(1,True)
        self.assertEqual(node.docked_rendezvous_id,2)
        node.receive(codec.encode_activate(2))
        self.assertEqual(node.task.decision['rendezvous_id'],1)
        self.assertEqual(node.docked_rendezvous_id,2)

    def run_rounds(self, found_round):
        scene, mission, codec, nodes, prepared, plans = self.setup_system()
        leader = LeaderPipeline(scene, mission, codec, nodes[1])
        writes = []; executed = []; reads = []
        for step in range(200):
            now = step*.1
            leader.tick(now, True)
            for request in leader.drain_requests():
                node = nodes[request['peer_id']]
                if request['operation'] == 'WRITE':
                    writes.append(request['bits'])
                    self.assertTrue(node.receive(request['bits']))
                    leader.on_event('WRITE_CONFIRMED', request['request_id'], request['peer_id'], now=now)
                elif request['operation'] == 'SEND':
                    node.receive(request['bits'])
                    leader.on_event('SEND_COMPLETED', request['request_id'], request['peer_id'], now=now)
                else:
                    reads.append(request)
                    leader.on_event('READ_COMPLETED', request['request_id'], request['peer_id'], node.result_bits(), now=now)
            for identity, node in nodes.items():
                for action in node.drain_actions():
                    if action['kind'] == 'execute':
                        decision = action['decision']; executed.append((identity, decision['round_id']))
                        found = identity == 2 and decision['round_id'] == found_round
                        regions = [decision['visits'][0]['region_id']] if found else []
                        node.observe_execution(decision['round_id'], True, found, found_regions=regions)
            if leader.phase in ('complete', 'failed'): break
        self.assertEqual(leader.phase, 'complete', leader.error)
        self.assertEqual(len([b for b in writes if b.startswith('01')]), 2)
        self.assertEqual(len([b for b in writes if b.startswith('10')]), 2)
        self.assertEqual(len([b for b in writes if b.startswith('00')]), 2*(found_round-1))
        self.assertTrue(all(len(b)==7 for b in writes if b.startswith('00')))
        self.assertEqual(len(executed), 3*found_round)
        self.assertEqual(len(prepared), 3*found_round)
        self.assertEqual(len(reads), 2*found_round)
        self.assertTrue(all(nodes[identity].plan == plans[name]
                            for name, identity in codec.catalog['addresses'].items()))

    def test_later_round_only_sends_short_activation(self): self.run_rounds(2)

    def test_found_first_round_stops_without_activating_remaining_plan(self): self.run_rounds(1)


if __name__ == '__main__': unittest.main()
