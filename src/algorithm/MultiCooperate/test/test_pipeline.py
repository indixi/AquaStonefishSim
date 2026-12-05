import unittest
from test_allocation import fixture
from multi_cooperate.task_encoding.catalog import build_catalog
from multi_cooperate.task_encoding.codec import TaskCodec
from multi_cooperate.communication.pipeline import PipelineEndpoint,LeaderPipeline,encode_start,decode_result

class PipelineTest(unittest.TestCase):
    def setup_pipeline(self):
        scene,mission=fixture();codec=TaskCodec(build_catalog(scene,mission),scene)
        plans=[]
        nodes={i:PipelineEndpoint(codec.for_robot(n),lambda d,n=n:plans.append((n,d['round_id'])))
               for n,i in codec.catalog['addresses'].items()}
        leader=LeaderPipeline(scene,mission,codec,nodes[1])
        return leader,nodes,plans
    def pump(self,leader,nodes,now,requests):
        for r in leader.drain_requests():
            requests.append(r);peer=nodes[r['peer_id']]
            if r['operation']=='WRITE':
                self.assertTrue(peer.receive(r['bits']))
                leader.on_event('WRITE_CONFIRMED',r['request_id'],r['peer_id'],now=now)
            elif r['operation']=='SEND':
                self.assertFalse(peer.receive(r['bits']))
                leader.on_event('SEND_COMPLETED',r['request_id'],r['peer_id'],now=now)
            else:
                leader.on_event('READ_COMPLETED',r['request_id'],r['peer_id'],peer.result_bits(),now=now)
    def test_two_round_pipeline_reports_only_after_return_and_stops_when_found(self):
        leader,nodes,plans=self.setup_pipeline();requests=[];executions=[]
        for step in range(200):
            now=step*.1;leader.tick(now,True)
            self.pump(leader,nodes,now,requests)
            for identity,node in nodes.items():
                for action in node.drain_actions():
                    if action['kind']=='execute':
                        executions.append((identity,action['decision']['round_id']))
                        node.observe_execution(action['decision']['round_id'],True,identity==3 and action['decision']['round_id']==2)
            if leader.phase in ('complete','failed'):break
        self.assertEqual(leader.phase,'complete',leader.error)
        self.assertTrue(leader.found)
        self.assertEqual(len(plans),6);self.assertEqual(len(executions),6)
        self.assertEqual([r['operation'] for r in requests].count('READ'),4)
        self.assertEqual(len(leader.history),2)
        self.assertFalse(any(leader.history[0]['results'].values()))
        self.assertTrue(leader.history[1]['results']['follower_2'])
        self.assertTrue(all(n.phase=='complete' for n in nodes.values()))
    def test_no_movement_before_start_and_duplicate_start_is_idempotent(self):
        leader,nodes,_=self.setup_pipeline();leader.tick(0,True)
        r=leader.drain_requests()[0];node=nodes[r['peer_id']]
        node.receive(r['bits']);self.assertEqual(node.drain_actions(),[])
        self.assertFalse(decode_result(node.result_bits())['ready'])
        node.receive(encode_start(1));node.receive(encode_start(1))
        self.assertEqual(len(node.drain_actions()),1)
        with self.assertRaises(ValueError):node.receive(encode_start(2))
    def test_motion_does_not_trigger_queries_and_stale_result_is_not_not_found(self):
        leader,nodes,_=self.setup_pipeline();requests=[]
        for i in range(20):leader.tick(i,True);self.pump(leader,nodes,i,requests)
        self.assertEqual(leader.phase,'exploring')
        self.assertFalse(any(r['operation']=='READ' for r in requests))
        nodes[1].observe_execution(1,True,False)
        leader.tick(21,True);self.pump(leader,nodes,21,requests)
        self.assertEqual(leader.phase,'waiting_report');self.assertEqual(leader.history,[])
        # At a berth before START/return is not a completed exploration report.
        self.assertFalse(decode_result(nodes[2].result_bits())['ready'])
    def test_returned_result_is_hidden_when_execution_status_stale(self):
        leader,nodes,_=self.setup_pipeline();leader.tick(0,True)
        r=leader.drain_requests()[0];node=nodes[r['peer_id']]
        node.receive(r['bits']);node.receive(encode_start(1));node.observe_execution(1,True,True)
        self.assertTrue(decode_result(node.result_bits())['found'])
        result=decode_result(node.result_bits(fresh=False))
        self.assertFalse(result['ready']);self.assertFalse(result['found'])

    def test_lost_start_cannot_be_reported_as_completed_search(self):
        leader,nodes,_=self.setup_pipeline();requests=[]
        for step in range(100):
            now=step*.1;leader.tick(now,True)
            for r in leader.drain_requests():
                requests.append(r);peer=nodes[r['peer_id']]
                if r['operation']=='WRITE':
                    peer.receive(r['bits']);leader.on_event('WRITE_CONFIRMED',r['request_id'],r['peer_id'],now=now)
                elif r['operation']=='SEND':
                    if r['peer_id']!=3:peer.receive(r['bits'])  # Lose follower_2 START.
                    leader.on_event('SEND_COMPLETED',r['request_id'],r['peer_id'],now=now)
                else:leader.on_event('READ_COMPLETED',r['request_id'],r['peer_id'],peer.result_bits(),now=now)
            for node in nodes.values():
                for action in node.drain_actions():
                    if action['kind']=='execute':node.observe_execution(action['decision']['round_id'],True,False)
        self.assertEqual(nodes[3].phase,'armed');self.assertEqual(leader.history,[])
        leader.tick(1000,True)
        self.assertEqual(leader.phase,'failed');self.assertIn('timeout',leader.error)

    def test_previous_round_status_cannot_complete_the_new_round(self):
        leader,nodes,_=self.setup_pipeline();leader.tick(0,True)
        r=leader.drain_requests()[0];node=nodes[r['peer_id']]
        node.receive(r['bits']);node.receive(encode_start(1));node.observe_execution(1,True,False)
        decision=dict(node.task.decision,round_id=2)
        node.receive(node.codec.encode_task(decision));node.receive(encode_start(2))
        node.observe_execution(1,True,True)
        self.assertFalse(decode_result(node.result_bits())['ready']);self.assertFalse(node.found)

if __name__=='__main__':unittest.main()
