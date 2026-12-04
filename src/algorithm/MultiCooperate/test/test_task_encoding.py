import copy
import unittest
from test_allocation import fixture
from multi_cooperate.task_encoding.catalog import build_catalog,validate_catalog
from multi_cooperate.task_encoding.codec import TaskCodec
from multi_cooperate.task_encoding.fragments import pack,Assembler

class TaskEncodingTests(unittest.TestCase):
    def setUp(self):
        self.scene,self.mission=fixture();self.catalog=build_catalog(self.scene,self.mission)
        self.codec=TaskCodec(self.catalog,self.scene,"follower_1")
    def decision(self):
        return dict(round_id=1,visits=self.mission["rounds"][0]["assignments"]["follower_1"],rendezvous_id=1)
    def test_pdf_roundtrip_and_fragmented_transport(self):
        d=self.decision();bits=self.codec.encode_task(d)
        self.assertGreater(len(bits),15)
        self.assertEqual(self.codec.decode_task(bits),d)
        a=Assembler();decoded=None
        for frame in pack(bits,1):
            self.assertEqual(len(frame),15);decoded=a.receive(frame)
        self.assertEqual(self.codec.decode_task(decoded),d)
        self.assertEqual(build_catalog(self.scene,self.mission),self.catalog)
        self.assertEqual(self.catalog["regions"],list(range(1,7)))
    def test_ordered_multivisit_and_empty(self):
        d=self.decision();d["visits"]+=self.mission["rounds"][0]["assignments"]["leader"]
        self.assertEqual(self.codec.decode_task(self.codec.encode_task(d)),d)
        d["visits"]=[]
        self.assertEqual(self.codec.decode_task(self.codec.encode_task(d)),d)
    def test_catalog_robot_round_and_region_validation(self):
        bad=copy.deepcopy(self.catalog);bad["regions"].reverse()
        with self.assertRaises(ValueError):validate_catalog(bad,self.scene)
        bad=copy.deepcopy(self.catalog);bad["scene_id"]="wrong"
        with self.assertRaises(ValueError):validate_catalog(bad,self.scene)
        d=self.decision()
        for value in (0,32,True):
            with self.assertRaises(ValueError):self.codec.encode_task(dict(d,round_id=value))
        with self.assertRaises(ValueError):self.codec.for_robot("leader").decode_task(self.codec.encode_task(d))
        with self.assertRaises(ValueError):self.codec.encode_task(dict(d,visits=[dict(region_id=99,mode=1)]))
    def test_result_semantics_stop_and_malformed(self):
        report=dict(round_id=1,accepted=True,planned=True,completed=False,found=False,failed=False,found_regions=[])
        self.assertEqual(self.codec.decode_report(self.codec.encode_report(report)),report)
        report.update(completed=True,found=True,found_regions=[2,5])
        self.assertEqual(self.codec.decode_report(self.codec.encode_report(report)),report)
        with self.assertRaises(ValueError):self.codec.encode_report(dict(report,completed=False))
        self.assertEqual(self.codec.decode_stop(self.codec.encode_stop(1,True)),(1,True))
        for bits in ("","x"*15,"11"+"0"*13):
            with self.assertRaises(ValueError):self.codec.decode_task(bits)
        bits=self.codec.encode_task(self.decision())
        for bad in (bits[:-1],bits+"1"):
            with self.assertRaises(ValueError):self.codec.decode_task(bad)

if __name__=="__main__":unittest.main()
