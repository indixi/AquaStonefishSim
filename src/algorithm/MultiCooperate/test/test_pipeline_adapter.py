import ast
import json
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
from test_allocation import fixture
from multi_cooperate.task_encoding.catalog import build_catalog
from multi_cooperate.task_encoding.codec import TaskCodec
from multi_cooperate.communication.pipeline import PipelineEndpoint,encode_start,decode_result
from multi_cooperate.scenario_helpers.signals import ScenarioSignals

class PipelineAdapterTest(unittest.TestCase):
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
        node.endpoint.observe_execution(1,True,True)
        node.execution_at=0.
        node.on_event(self.event('DATA_REQUEST','query-1'))
        result=decode_result(sent[-1].bits);self.assertFalse(result['ready']);self.assertFalse(result['found'])
        node.execution_at=10.
        node.on_event(self.event('DATA_REQUEST','query-2'))
        result=decode_result(sent[-1].bits);self.assertTrue(result['ready']);self.assertTrue(result['found'])
        self.assertEqual(sent[-1].operation,3)
        node.docked_geometry=lambda names:False
        node.on_event(self.event('DATA_REQUEST','query-3'))
        result=decode_result(sent[-1].bits);self.assertFalse(result['ready']);self.assertFalse(result['found'])
    def test_stop_is_acknowledged_and_duplicate_stop_is_idempotent(self):
        node,sent,_,stops=self.adapter()
        node.on_event(self.event('DATA_RECEIVED','stop-1',node.endpoint.codec.encode_stop(1)))
        self.assertEqual(sent[-1].operation,4)
        node.on_event(self.event('DATA_RECEIVED','stop-2',node.endpoint.codec.encode_stop(1)))
        self.assertEqual([r.operation for r in sent],[4,4])
        self.assertEqual([s.data for s in stops],['complete'])

    def test_only_own_current_broadcast_completion_opens_response_window(self):
        node,_,decisions,_=self.adapter();node.identity=1
        node.signals=ScenarioSignals(1);node.signals.update(1,'armed',True,0);node.signals.begin_start(8.)
        event=NS(node_id=2,peer_id=0,kind='AUXILIARY_SENT',request_id='1:pulse',bits='',detail='pulse')
        node.on_event(event)
        self.assertIsNone(node.signals.start_sent_at)
        event.node_id=1;event.request_id='0:pulse';node.on_event(event)
        self.assertIsNone(node.signals.start_sent_at)
        event.request_id='1:pulse';node.on_event(event)
        self.assertEqual(node.signals.start_sent_at,10.)
        self.assertEqual(decisions,[])  # local TX completion cannot replace optical peer evidence

if __name__=='__main__':unittest.main()
