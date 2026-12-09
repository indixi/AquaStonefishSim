import unittest
import ast
import threading
from pathlib import Path
from types import SimpleNamespace as NS
from test_allocation import fixture
from multi_cooperate.task_encoding.catalog import build_catalog
from multi_cooperate.task_encoding.codec import TaskCodec
from multi_cooperate.communication.pipeline import PipelineEndpoint, encode_start


class CompactReportTest(unittest.TestCase):
    def test_executor_collects_only_current_local_search_regions(self):
        tree=ast.parse((Path(__file__).resolve().parents[1]/'scripts/robot_executor.py').read_text(encoding='utf-8'))
        cls=next(n for n in tree.body if isinstance(n,ast.ClassDef))
        method=next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name=='detect')
        logs=[];env={'rospy':NS(loginfo=lambda *a:logs.append(a))};exec(compile(ast.Module(body=[method],type_ignores=[]),'<detector>','exec'),env)
        node=NS(name='leader',lock=threading.RLock(),current_round=None,stopped=False,arrived=False,
                found_regions=set(),search_regions={2},found=False)
        detect=lambda region:env['detect'](node,NS(data=region))
        detect(2);self.assertFalse(node.found)
        node.current_round=1
        detect(1);self.assertFalse(node.found)
        detect(2);detect(2);self.assertEqual(node.found_regions,{2});self.assertTrue(node.found)
        self.assertEqual(len(logs),1)
        node.current_round=2;node.search_regions={3};node.found_regions=set();node.found=False
        detect(2);self.assertFalse(node.found)
        node.arrived=True;detect(3);self.assertFalse(node.found)

    def endpoint(self):
        scene,_=fixture();codec=TaskCodec(build_catalog(scene),scene,'follower_1')
        endpoint=PipelineEndpoint(codec,lambda d:None)
        endpoint.accept_local(dict(round_id=1,rendezvous_id=1,
            visits=[dict(region_id=i,mode=1) for i in (1,2)]))
        endpoint.receive(encode_start(1))
        return endpoint

    def test_unready_is_silent_not_a_negative_result(self):
        endpoint=self.endpoint()
        self.assertIsNone(endpoint.result_bits())
        endpoint.observe_execution(1,True)
        self.assertEqual(endpoint.result_bits(),'0')
        self.assertIsNone(endpoint.result_bits(fresh=False))

    def test_region_list_is_retained_deduplicated_and_reset_per_round(self):
        endpoint=self.endpoint()
        endpoint.observe_execution(1,False,True,found_regions=[2,2])
        self.assertIsNone(endpoint.result_bits())
        endpoint.observe_execution(1,True,True,found_regions=[2])
        self.assertEqual(endpoint.codec.paper.decode_result(endpoint.result_bits()),[2])
        endpoint.accept_local(dict(round_id=2,rendezvous_id=1,visits=[]))
        self.assertEqual(endpoint.found_regions,[])
        endpoint.receive(encode_start(2));endpoint.observe_execution(2,True)
        self.assertEqual(endpoint.result_bits(),'0')


if __name__=='__main__':unittest.main()
