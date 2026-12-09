"""Real protocol/frame + local route execution, using ideal kinematics.

Frames traverse an ideal channel with real frame airtime and CRC encoding;
this is not a camera/rendering or Stonefish dynamics acceptance test.
"""
import math
import unittest
from test_allocation import fixture
from multi_cooperate.interfaces import plan_robot,point_in_region
from multi_cooperate.execution.follower import RouteExecutor
from multi_cooperate.task_encoding.catalog import build_catalog
from multi_cooperate.task_encoding.codec import TaskCodec
from multi_cooperate.communication.pipeline import PipelineEndpoint,LeaderPipeline
from optical_comm.codecs import make_codec
from optical_comm.protocol.frame import FrameCodec,Kind,ResultCodec
from optical_comm.protocol.state_machine import Protocol,ProtocolConfig
from optical_comm.physical.link import Transmitter,Timing

class PipelineIntegrationTest(unittest.TestCase):
    def run_pipeline(self,drop_ack=False,drop_stop_ack=False,drop_activate_ack=False):
        scene,mission=fixture();codec=TaskCodec(build_catalog(scene,mission),scene)
        names=codec.catalog['addresses'];by_id={i:n for n,i in names.items()}
        poses={n:r['pose'][:] for n in names for r in scene['robots'] if r['name']==n}
        velocities={n:[0.,0.] for n in names};found={n:False for n in names}
        prepared=[];executed=[];executors={};decisions={}
        def prepare(name,decision):
            plan=plan_robot(scene,name,decision,poses[name])
            self.assertTrue(plan['coverage']);prepared.append((name,decision['round_id']))
        endpoints={i:PipelineEndpoint(codec.for_robot(n),lambda d,n=n:prepare(n,d)) for n,i in names.items()}
        leader=LeaderPipeline(scene,mission,codec,endpoints[1],round_timeout=900.)
        cfg=ProtocolConfig(ack_timeout=7.,read_timeout=10.,app_timeout=2.,max_retries=1)
        protocols={i:Protocol('leader' if i==1 else 'follower',i,config=cfg,
                              max_payload_bits=255,ack_after_accept=True) for i in by_id}
        frames=FrameCodec(8,8);results=ResultCodec(len(scene['regions']),len(scene['regions']))
        tx=Transmitter(make_codec('hue_1bit'),frames,Timing(),result_frames=results)
        target_id=mission['rounds'][1]['assignments']['follower_2'][0]['region_id']
        target=next(r['vertices'] for r in scene['regions'] if r['id']==target_id)
        docks=scene['rendezvous'][0]['poses'];active=None;dropped=False;dropped_stop=False;dropped_activate=False;sent=[];replies=[];actions=[]
        dt=.05;closest=math.inf
        for step in range(24000):
            now=step*dt
            berth_ready=all(math.dist(poses[n][:3],docks[n][:3])<.12
                            and abs(math.atan2(math.sin(poses[n][3]-docks[n][3]),math.cos(poses[n][3]-docks[n][3])))<.12
                            and math.hypot(*velocities[n])<.08 for n in names)
            leader.tick(now,berth_ready)
            for r in leader.drain_requests():
                if r['operation']=='SEND':protocols[1].submit_unconfirmed(r['peer_id'],r['bits'],r['request_id'],now)
                else:protocols[1].submit(r['operation'],r['peer_id'],r['bits'],r['request_id'],now)
            for protocol in protocols.values():protocol.tick(now)
            if active is not None and now>=active[2]:
                identity,frame,_=active;active=None
                recovered=(results.decode(results.encode(frame),protocols[1].pending.frame.address) if frame.kind==Kind.REPLY
                           else frames.decode(frames.encode(frame)))
                if drop_ack and not dropped and identity==2 and frame.kind==Kind.ACK:dropped=True
                elif drop_activate_ack and not dropped_activate and identity==2 and frame.kind==Kind.ACK and endpoints[2].round_id==2 and endpoints[2].phase=='armed':
                    dropped_activate=True
                elif drop_stop_ack and not dropped_stop and identity==2 and frame.kind==Kind.ACK and endpoints[2].phase=='complete':
                    dropped_stop=True
                else:
                    for peer in ((2,3) if identity==1 else (1,)):protocols[peer].receive(recovered,now)
                protocols[identity].tx_done(frame,now)
            for identity,protocol in protocols.items():
                for event in protocol.drain_events():
                    if identity==1:leader.on_event(event.kind,event.request_id,event.peer_id,event.bits,event.detail,now)
                    elif event.kind=='DATA_RECEIVED':
                        ack=endpoints[identity].receive(event.bits)
                        protocol.accept_write(event.request_id,now,ack=ack)
                    elif event.kind=='DATA_REQUEST':
                        bits=endpoints[identity].result_bits(fresh=True)
                        replies.append((identity,endpoints[identity].phase,bits))
                        if bits is not None:protocol.provide_bits(event.request_id,bits,now)
            for identity,node in endpoints.items():
                name=by_id[identity]
                for action in node.drain_actions():
                    actions.append((name,action['kind']))
                    if action['kind']=='execute':
                        decision=action['decision'];executed.append((name,decision['round_id']))
                        decisions[name]=decision;executors[name]=RouteExecutor(scene,name,decision,poses[name],{})
                        found[name]=False
                    else:self.assertFalse(action['failed'])
            # Neighbor observations are positions/velocities only; no robot's
            # found flag or local report is handed to the leader coordinator.
            updates={}
            for name,executor in executors.items():
                neighbors=[dict(name=n,position=poses[n][:2],velocity=velocities[n]) for n in names if n!=name]
                updates[name]=executor.update(poses[name],velocities[name],neighbors,dt)
            for name,result in updates.items():
                poses[name]=[p+dt*v for p,v in zip(poses[name],result['velocity'])]
                velocities[name]=result['velocity'][:2]
                found[name]=found[name] or point_in_region(poses[name][:2],target)
                endpoints[names[name]].observe_execution(decisions[name]['round_id'],result['arrived'],found[name],found_regions=[target_id] if found[name] else [])
            for i,name in enumerate(names):
                for other in list(names)[:i]:closest=min(closest,math.dist(poses[name][:2],poses[other][:2]))
            if active is None:
                outgoing=[(i,f) for i,p in protocols.items() for f in p.drain_tx()]
                self.assertLessEqual(len(outgoing),1,'half-duplex transmit collision')
                if outgoing:
                    identity,frame=outgoing[0];sent.append((identity,frame))
                    active=(identity,frame,now+tx.duration(frame))
            if leader.phase in ('complete','failed'):break
        self.assertEqual(leader.phase,'complete',leader.error)
        self.assertEqual(len(leader.history),2)
        self.assertFalse(any(leader.history[0]['results'].values()))
        self.assertTrue(leader.history[1]['results']['follower_2'])
        self.assertTrue(leader.found)
        expected={(n,r) for n in names for r in (1,2)}
        self.assertEqual(set(prepared),expected);self.assertEqual(len(prepared),6)
        self.assertEqual(set(executed),expected);self.assertEqual(len(executed),6)
        self.assertTrue(all(e.phase=='complete' for e in endpoints.values()))
        self.assertEqual(len(replies),4);self.assertTrue(all(phase=='docked' for _,phase,_ in replies))
        self.assertEqual([codec.paper.decode_result(bits) for _,_,bits in replies],[[],[],[],[target_id]])
        self.assertEqual([bits for _,_,bits in replies[:3]],['0','0','0'])
        self.assertEqual(leader.history[-1]['found_regions']['follower_2'],[target_id])
        # Two full-plan ACKs, two cached-round activation ACKs and two STOP ACKs; START has no ACK.
        self.assertEqual(len([f for _,f in sent if f.kind==Kind.ACK]),6+int(drop_ack)+int(drop_stop_ack)+int(drop_activate_ack))
        plan_frames=[f for _,f in sent if f.kind==Kind.WRITE and f.bits.startswith('01')]
        activate_frames=[f for _,f in sent if f.kind==Kind.WRITE and f.bits.startswith('00')]
        self.assertEqual(len(plan_frames),2+int(drop_ack))
        self.assertEqual(len(activate_frames),2+int(drop_activate_ack))
        self.assertTrue(all(len(f.bits)==7 for f in activate_frames))
        stop_frames=[f for _,f in sent if f.kind==Kind.WRITE and f.bits.startswith('10')]
        self.assertEqual(len(stop_frames),2+int(drop_stop_ack))
        self.assertEqual(sorted(n for n,kind in actions if kind=='stop'),sorted(names))
        self.assertEqual(dropped,drop_ack)
        self.assertEqual(dropped_stop,drop_stop_ack)
        self.assertEqual(dropped_activate,drop_activate_ack)
        self.assertGreaterEqual(closest,.65-1e-6)
        for name in names:self.assertLess(math.dist(poses[name][:3],docks[name][:3]),.13)
        return now
    def test_two_round_search_and_optical_rendezvous_reports(self):self.run_pipeline()
    def test_lost_task_ack_retries_without_duplicate_planning_or_execution(self):self.run_pipeline(drop_ack=True)
    def test_lost_activation_ack_retries_without_duplicate_planning(self):self.run_pipeline(drop_activate_ack=True)
    def test_lost_stop_ack_retries_without_repeating_stop_action(self):self.run_pipeline(drop_stop_ack=True)

if __name__=='__main__':unittest.main()
