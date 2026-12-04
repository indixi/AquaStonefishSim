"""Task sessions through real optical frames, including lost ACK/REPLY."""
import unittest
from test_allocation import fixture
from multi_cooperate.interfaces import plan_robot
from multi_cooperate.task_encoding.catalog import build_catalog
from multi_cooperate.task_encoding.codec import TaskCodec
from multi_cooperate.communication.session import TaskEndpoint,LeaderSession
from optical_comm.protocol.frame import FrameCodec,Kind
from optical_comm.protocol.state_machine import Protocol,ProtocolConfig

class TaskOpticalStackTest(unittest.TestCase):
    def test_three_local_planners_loss_and_duplicate_frames(self):
        scene,mission=fixture();codec=TaskCodec(build_catalog(scene,mission),scene)
        row=mission["rounds"][0]
        decisions={n:dict(round_id=1,visits=v,rendezvous_id=1) for n,v in row["assignments"].items()}
        plans={}
        def dispatch(name,d):
            self.assertNotIn(name,plans)
            plans[name]=plan_robot(scene,name,d)
        endpoints={i:TaskEndpoint(codec.for_robot(n),lambda d,n=n:dispatch(n,d))
                   for n,i in codec.catalog["addresses"].items()}
        leader=LeaderSession(codec,decisions,"leader",endpoints[1]);leader.start()
        cfg=ProtocolConfig(ack_timeout=1,read_timeout=1,app_timeout=1,max_retries=2)
        nodes={i:Protocol("leader" if i==1 else "follower",i,config=cfg,peers=[2,3]) for i in (1,2,3)}
        frames=FrameCodec();now=0.;dropped_ack=False;dropped_reply=False;retries=0
        for step in range(500):
            for r in leader.drain_requests():nodes[1].submit(r["operation"],r["peer_id"],r["bits"],r["request_id"],now)
            outgoing=[]
            for identity,node in nodes.items():
                node.tick(now)
                outgoing.extend((identity,f) for f in node.drain_tx())
            self.assertLessEqual(len(outgoing),1,"half-duplex requires only one transmitter")
            for identity,frame in outgoing:
                recovered=frames.decode(frames.encode(frame))
                drop=False
                # Lose a final-task ACK: the complete task must not dispatch twice.
                if identity==2 and frame.kind==Kind.ACK and endpoints[2].report and not dropped_ack:
                    dropped_ack=True;drop=True
                if identity==2 and frame.kind==Kind.REPLY and not dropped_reply:
                    dropped_reply=True;drop=True
                if not drop:
                    for peer in ((2,3) if identity==1 else (1,)):
                        nodes[peer].receive(recovered,now)
                nodes[identity].tx_done(frame,now)
            for identity,node in nodes.items():
                for event in node.drain_events():
                    if event.kind=="RETRY":retries+=1
                    if identity==1:leader.on_event(event.kind,event.request_id,event.peer_id,event.bits,event.detail)
                    elif event.kind=="DATA_RECEIVED":endpoints[identity].receive_frame(event.bits)
                    elif event.kind=="DATA_REQUEST":node.provide_bits(event.request_id,endpoints[identity].reply_frame(),now)
            if leader.state in ("complete","failed"):break
            now+=.1
        self.assertEqual(leader.state,"complete",leader.error)
        self.assertEqual(set(plans),{"leader","follower_1","follower_2"})
        self.assertEqual(retries,2)
        self.assertTrue(dropped_ack and dropped_reply)
        self.assertTrue(all(r["planned"] and not r["completed"] and not r["found"] for r in leader.reports.values()))
if __name__=="__main__":unittest.main()
