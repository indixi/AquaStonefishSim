import ast
import json
import math
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
from test_allocation import fixture
from multi_cooperate.task_encoding.catalog import build_catalog
from multi_cooperate.task_encoding.codec import TaskCodec
from multi_cooperate.communication.pipeline import PipelineEndpoint,encode_start

class PipelineAdapterTest(unittest.TestCase):
    def test_receiver_checks_current_berth_while_next_destination_changes(self):
        node, _, _, _ = self.adapter()
        del node.docked_geometry
        scene, _ = fixture()
        poses = {r['name']: list(r['pose']) for r in scene['robots']}
        destination = {name: [p[0]+1., p[1], p[2], p[3]] for name, p in poses.items()}
        scene['rendezvous'].append(dict(id=2, poses=destination))
        node.scene = scene
        def odom(p):
            return NS(header=NS(stamp=NS(to_sec=lambda: 10.)),
                      pose=NS(pose=NS(position=NS(x=p[0],y=p[1],z=p[2]),orientation=NS(w=1.,x=0.,y=0.,z=0.))),
                      twist=NS(twist=NS(linear=NS(x=0.,y=0.,z=0.),angular=NS(z=0.))))
        node.odom = {node.name: odom(poses[node.name])}
        env = type(node).docked_geometry.__globals__
        env['math'] = math
        env['rospy'].Time = NS(now=lambda: NS(to_sec=lambda: 10.))
        node.endpoint.task.decision['rendezvous_id'] = 2
        self.assertTrue(node.docked_geometry([node.name]))  # Still at initial station, ACK/START allowed.
        node.endpoint.docked_rendezvous_id = 2
        self.assertFalse(node.docked_geometry([node.name]))
        node.odom[node.name] = odom(destination[node.name])
        node.endpoint.task.decision['rendezvous_id'] = 1
        self.assertTrue(node.docked_geometry([node.name]))  # Next task cannot move the current berth.

    def adapter(self):
        scene,mission=fixture();codec=TaskCodec(build_catalog(scene,mission),scene,'follower_1')
        row=mission['rounds'][0];decision=dict(round_id=1,rendezvous_id=1,visits=row['assignments']['follower_1'])
        tree=ast.parse((Path(__file__).resolve().parents[1]/'scripts/pipeline_node.py').read_text(encoding='utf-8-sig'))
        cls=next(n for n in tree.body if isinstance(n,ast.ClassDef))
        class Request(NS):ACCEPT_WRITE=4;ACCEPT_SILENT=6;PROVIDE=3
        env={'rospy':NS(loginfo=lambda *a:None,logwarn=lambda *a:None,logdebug=lambda *a:None),'CommRequest':Request,
             'time':NS(monotonic=lambda:10.),'String':NS,'json':json}
        exec(compile(ast.Module(body=[cls],type_ignores=[]),'<pipeline-adapter>','exec'),env)
        node=env['PipelineNode'].__new__(env['PipelineNode'])
        node.lock=threading.RLock();node.identity=2;node.name='follower_1';node.leader=None;node.error=''
        node.endpoint=PipelineEndpoint(codec,lambda d:None);node.endpoint.accept_local(decision)
        node.awaiting_silent=None;node.silent_deadline=None;node.last_task_at=0.;node.execution_at=10.
        sent=[];decisions=[];stops=[]
        node.requests=NS(publish=sent.append);node.decisions=NS(publish=decisions.append);node.stops=NS(publish=stops.append)
        node.docked_geometry=lambda names:True
        return node,sent,decisions,stops
    def event(self,kind,token,bits=''):
        return NS(node_id=2,peer_id=1,kind=kind,request_id=token,bits=bits,detail='')
    def test_start_moves_only_after_local_silent_token_is_consumed(self):
        node,sent,decisions,_=self.adapter()
        node.on_event(self.event('DATA_RECEIVED','start-1',encode_start(1)))
        self.assertEqual([(r.operation,r.request_id) for r in sent],[(6,'start-1')])
        self.assertEqual(decisions,[])
        node.on_event(self.event('WRITE_ACCEPTED_SILENT','other'))
        self.assertEqual(decisions,[])
        node.on_event(self.event('WRITE_ACCEPTED_SILENT','start-1'))
        self.assertEqual(len(decisions),1);self.assertEqual(json.loads(decisions[0].data)['round_id'],1)
        self.assertIsNone(node.awaiting_silent)
    def test_reply_masks_found_until_fresh_local_return(self):
        node,sent,_,_=self.adapter()
        node.endpoint.receive(encode_start(1));node.endpoint.drain_actions()
        node.endpoint.observe_execution(1,True,True,found_regions=[node.endpoint.task.decision['visits'][0]['region_id']])
        node.execution_at=0.
        node.on_event(self.event('DATA_REQUEST','query-1'))
        self.assertEqual(sent,[])
        node.execution_at=10.
        node.on_event(self.event('DATA_REQUEST','query-2'))
        self.assertEqual(node.endpoint.codec.paper.decode_result(sent[-1].bits),node.endpoint.found_regions)
        self.assertEqual(sent[-1].operation,3)
        node.docked_geometry=lambda names:False
        node.on_event(self.event('DATA_REQUEST','query-3'))
        self.assertEqual(len(sent),1)
    def test_stop_is_acknowledged_and_duplicate_stop_is_idempotent(self):
        node,sent,_,stops=self.adapter()
        node.on_event(self.event('DATA_RECEIVED','stop-1',node.endpoint.codec.encode_stop(1)))
        self.assertEqual(sent[-1].operation,4)
        node.on_event(self.event('DATA_RECEIVED','stop-2',node.endpoint.codec.encode_stop(1)))
        self.assertEqual([r.operation for r in sent],[4,4])
        self.assertEqual([s.data for s in stops],['complete'])

if __name__=='__main__':unittest.main()
