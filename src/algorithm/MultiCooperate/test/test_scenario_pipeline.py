"""Scene lamp signals drive the real pipeline, with no ROS status shortcut."""
import unittest
from test_allocation import fixture
from multi_cooperate.task_encoding.catalog import build_catalog
from multi_cooperate.task_encoding.codec import TaskCodec
from multi_cooperate.communication.pipeline import PipelineEndpoint,LeaderPipeline,encode_start
from multi_cooperate.scenario_helpers.signals import ScenarioSignals
from optical_comm.auxiliary import AuxiliaryLights
from optical_comm.vision.presence import ColorPresence


class ScenarioPipelineTest(unittest.TestCase):
    def test_broadcast_starts_both_followers_then_leader_and_return_is_optical(self):
        scene,mission=fixture();codec=TaskCodec(build_catalog(scene,mission),scene)
        nodes={i:PipelineEndpoint(codec.for_robot(n),lambda d:None) for n,i in codec.catalog['addresses'].items()}
        leader=LeaderPipeline(scene,mission,codec,nodes[1],auxiliary_start=True)
        helpers={i:ScenarioSignals(i) for i in nodes};lamps={i:AuxiliaryLights() for i in nodes}
        presence=ColorPresence();executed={};query=None
        for step in range(220):
            now=step*.04
            for i,node in nodes.items():
                helpers[i].update(node.round_id,node.phase,node.phase in ('armed','docked'),now)
            for i in nodes:
                if i==1:
                    counts={'BLUE':0,'GREEN':0}
                    for j in (2,3):
                        s=lamps[j].symbol(now)
                        if s!='OFF':counts[s]+=20
                    colors=presence.classify(counts)
                else:
                    s=lamps[1].symbol(now)
                    if query is not None:s='BLUE'  # beginning of the leader's real sync header
                    colors=() if s=='OFF' else (s,)
                helpers[i].observe(colors,now);helpers[i].tick(now)
                for event in helpers[i].drain_events():
                    if event=='START':nodes[i].receive(encode_start(nodes[i].round_id))
                    elif event=='START_CONFIRMED':leader.on_event('START_OBSERVED',leader.pending['request_id'],0,now=now)
                    elif event=='START_TIMEOUT':self.fail('unexpected START observation timeout')
            leader.tick(now,True if leader.phase=='waiting_ready' else helpers[1].report_ready)
            for r in leader.drain_requests():
                if r['operation']=='WRITE':
                    nodes[r['peer_id']].receive(r['bits']);leader.on_event('WRITE_CONFIRMED',r['request_id'],r['peer_id'],now=now)
                elif r['operation']=='SIGNAL_START':helpers[1].begin_start(now)
                elif r['operation']=='READ':query=r
                else:self.fail('scene mode must not send per-peer START frames')
            for i,node in nodes.items():
                for action in node.drain_actions():
                    if action['kind']=='execute':executed[i]=now
                if i in executed and now-executed[i]>2:node.observe_execution(node.round_id,True,i==2)
                lamps[i].accept(helpers[i].command(now),now)
                key=lamps[i].output(now,lamps[i].symbol(now))
                if key is not None:helpers[i].start_sent(key,now)
            if query is not None and helpers[2].suppressed and helpers[3].suppressed:break
        self.assertEqual(set(executed),{1,2,3})
        self.assertGreaterEqual(executed[1],max(executed[2],executed[3]))
        self.assertLess(executed[1]-min(executed[2],executed[3]),.5)
        self.assertTrue(helpers[1].rendezvous_ready)
        self.assertIsNotNone(query)
        self.assertTrue(all(helpers[i].suppressed for i in (2,3)))
        self.assertTrue(all(lamps[i].symbol(now)=='OFF' for i in (2,3)))


if __name__=='__main__':unittest.main()
