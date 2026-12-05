import unittest
import ast
import threading
from pathlib import Path
from types import SimpleNamespace as NS
from test_allocation import fixture
from multi_cooperate.task_encoding.catalog import build_catalog
from multi_cooperate.task_encoding.codec import TaskCodec
from multi_cooperate.communication.session import TaskEndpoint
from multi_cooperate.communication.direct import WholeTaskSession
from optical_comm.protocol.frame import FrameCodec,Kind
from optical_comm.protocol.state_machine import Protocol,ProtocolConfig

class WholeTaskTest(unittest.TestCase):
    def adapter(self,fail=False):
        scene,mission=fixture();codec=TaskCodec(build_catalog(scene,mission),scene,'follower_1')
        row=mission['rounds'][0];decision=dict(round_id=1,visits=row['assignments']['follower_1'],rendezvous_id=1)
        tree=ast.parse((Path(__file__).resolve().parents[1]/'scripts/task_comm_node.py').read_text(encoding='utf-8-sig'))
        cls=next(n for n in tree.body if isinstance(n,ast.ClassDef))
        class Request(NS):ACCEPT_WRITE=4
        env={'rospy':NS(loginfo=lambda *a:None,logwarn=lambda *a:None),'CommRequest':Request}
        exec(compile(ast.Module(body=[cls],type_ignores=[]),'<task-adapter>','exec'),env)
        node=env['TaskCommNode'].__new__(env['TaskCommNode'])
        node.lock=threading.RLock();node.identity=2;node.name='follower_1';node.error=''
        messages=[];calls=[]
        def dispatch(d):
            if fail:raise ValueError('no route')
            calls.append(d)
        node.endpoint=TaskEndpoint(codec,dispatch);node.requests=NS(publish=messages.append)
        message=NS(node_id=2,peer_id=1,kind='DATA_RECEIVED',bits=codec.encode_task(decision),request_id='accept-1')
        return node,message,messages,calls
    def test_ros_adapter_approves_whole_task_once_per_receipt_without_replanning(self):
        node,msg,messages,calls=self.adapter();node.on_event(msg)
        msg.request_id='accept-2';node.on_event(msg)
        self.assertEqual(len(calls),1)
        self.assertEqual([(m.operation,m.request_id,m.bits) for m in messages],[(4,'accept-1',''),(4,'accept-2','')])
    def test_ros_adapter_failure_does_not_send_acceptance(self):
        node,msg,messages,calls=self.adapter(fail=True);node.on_event(msg)
        self.assertEqual(messages,[]);self.assertEqual(calls,[]);self.assertEqual(node.error,'no route')
    def run_transfer(self,lose_ack=False,reject=False):
        scene,mission=fixture();codec=TaskCodec(build_catalog(scene,mission),scene)
        row=mission['rounds'][0]
        decisions={n:dict(round_id=1,visits=v,rendezvous_id=1) for n,v in row['assignments'].items()}
        calls=[]
        def dispatch(name,decision):
            if reject and name=='follower_1':raise ValueError('no route')
            calls.append(name)
        endpoints={i:TaskEndpoint(codec.for_robot(n),lambda d,n=n:dispatch(n,d)) for n,i in codec.catalog['addresses'].items()}
        session=WholeTaskSession(codec,decisions,'leader',endpoints[1]);session.start()
        cfg=ProtocolConfig(ack_timeout=1,read_timeout=1,app_timeout=.2,max_retries=1)
        nodes={i:Protocol('leader' if i==1 else 'follower',i,config=cfg,max_payload_bits=255,ack_after_accept=True) for i in (1,2,3)}
        frames=FrameCodec(8,8);sent=[];dropped=False;requests=[]
        for step in range(200):
            now=step*.1
            for r in session.drain_requests():
                requests.append(r);nodes[1].submit(r['operation'],r['peer_id'],r['bits'],r['request_id'],now)
            outgoing=[]
            for identity,node in nodes.items():
                node.tick(now);outgoing.extend((identity,f) for f in node.drain_tx())
            self.assertLessEqual(len(outgoing),1)
            for identity,frame in outgoing:
                sent.append(frame);recovered=frames.decode(frames.encode(frame))
                if lose_ack and identity==2 and frame.kind==Kind.ACK and not dropped:dropped=True
                else:
                    for peer in ((2,3) if identity==1 else (1,)):nodes[peer].receive(recovered,now)
                nodes[identity].tx_done(frame,now)
            for identity,node in nodes.items():
                for event in node.drain_events():
                    if identity==1:session.on_event(event.kind,event.request_id,event.peer_id,event.bits,event.detail)
                    elif event.kind=='DATA_RECEIVED':
                        try:endpoints[identity].receive(event.bits)
                        except ValueError:continue
                        node.accept_write(event.request_id,now)
            if session.state in ('complete','failed'):break
        return session,sent,calls,requests
    def test_exactly_two_full_tasks_two_acks_and_no_read(self):
        session,sent,calls,requests=self.run_transfer()
        self.assertEqual(session.state,'complete',session.error)
        self.assertEqual([f.kind for f in sent],[Kind.WRITE,Kind.ACK,Kind.WRITE,Kind.ACK])
        self.assertEqual([len(r['bits']) for r in requests],[24,24])
        self.assertEqual(calls,['leader','follower_1','follower_2'])
        self.assertEqual(set(session.confirmations),{'follower_1','follower_2'})
    def test_lost_ack_retries_whole_task_without_duplicate_dispatch(self):
        session,sent,calls,_=self.run_transfer(lose_ack=True)
        self.assertEqual(session.state,'complete');self.assertEqual(len(sent),6)
        self.assertEqual(calls,['leader','follower_1','follower_2'])
    def test_failed_application_never_acknowledges_or_advances_peer(self):
        session,sent,calls,_=self.run_transfer(reject=True)
        self.assertEqual(session.state,'failed')
        self.assertTrue(all(f.kind==Kind.WRITE and f.address==2 for f in sent))
        self.assertEqual(calls,['leader']);self.assertEqual(session.confirmations,{})

if __name__=='__main__':unittest.main()
