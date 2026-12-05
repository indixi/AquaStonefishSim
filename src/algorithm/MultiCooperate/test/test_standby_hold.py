import unittest
import ast
import json
import threading
from pathlib import Path
from types import SimpleNamespace as NS
import xml.etree.ElementTree as ET
from test_allocation import fixture
from multi_cooperate.execution.hold import StandbyHold

class StandbyHoldTest(unittest.TestCase):
    def setUp(self):
        self.scene,_=fixture();self.pose=self.scene['robots'][0]['pose'][:]
        self.hold=StandbyHold(self.scene,'leader',{})
    def test_stability_then_disturbance_and_depth_heading_correction(self):
        for i in range(3):self.assertFalse(self.hold.update(self.pose,[0,0],[],.05)['ready'])
        self.assertTrue(self.hold.update(self.pose,[0,0],[],.05)['ready'])
        p=self.pose[:];p[0]+=.3;p[2]+=.2;p[3]+=.2
        result=self.hold.update(p,[0,0],[],.05)
        self.assertFalse(result['ready'])
        self.assertLess(result['velocity'][0],0)
        self.assertLess(result['velocity'][2],0)
        self.assertLess(result['velocity'][3],0)
    def test_velocity_and_close_neighbor_block_ready(self):
        for i in range(8):self.assertFalse(self.hold.update(self.pose,[.2,0],[],.05)['ready'])
        peer=dict(name='follower_1',position=[self.pose[0]+.3,self.pose[1]],velocity=[0,0])
        result=self.hold.update(self.pose,[0,0],[peer],.05)
        self.assertLess(result['velocity'][0],0);self.assertFalse(result['ready'])
    def test_reset_requires_new_stable_observations(self):
        for i in range(5):self.hold.update(self.pose,[0,0],[],.05)
        self.hold.reset()
        self.assertFalse(self.hold.update(self.pose,[0,0],[],.05)['ready'])
    def test_config_validation_preserves_neighbor_requirement(self):
        with self.assertRaises(ValueError):StandbyHold(self.scene,'leader',{'neighbor_range':.1})

    def adapter(self,enabled=True):
        path=Path(__file__).resolve().parents[1]/'scripts/robot_executor.py'
        cls=next(n for n in ast.parse(path.read_text(encoding='utf-8')).body if isinstance(n,ast.ClassDef))
        now=[1.1];env={'json':json,'String':NS,'state':lambda msg:(msg.pose,msg.velocity),
                      'rospy':NS(Time=NS(now=lambda:NS(to_sec=lambda:now[0])),logerr_throttle=lambda *a:None)}
        exec(compile(ast.Module(body=[cls],type_ignores=[]),'<executor>','exec'),env)
        node=env['ExecutorNode'].__new__(env['ExecutorNode'])
        node.lock=threading.RLock();node.name='leader';node.names=[r['name'] for r in self.scene['robots']]
        node.odom={r['name']:NS(pose=r['pose'][:],velocity=[0,0],header=NS(stamp=NS(to_sec=lambda:1.))) for r in self.scene['robots']}
        node.standby=self.hold if enabled else None;node.executor=None;node.pending=None;node.error=None
        node.stopped=False;node.terminal_hold=False;node.last_time=None;node.last_status=0.;node.current_round=None
        reports=[];commands=[];node.status=NS(publish=lambda msg:reports.append(json.loads(msg.data)))
        node.publish_velocity=lambda v,p,t:commands.append(v)
        return node,now,reports,commands
    def test_adapter_reports_waiting_not_exploration_return_and_invalidates_stale(self):
        node,now,reports,commands=self.adapter()
        for i in range(8):
            now[0]=1.1+i*.05
            for msg in node.odom.values():msg.header.stamp=NS(to_sec=lambda:now[0])
            node.tick(None)
        self.assertTrue(reports[-1]['ready']);self.assertFalse(reports[-1]['arrived'])
        self.assertIsNone(reports[-1]['round_id']);self.assertEqual(reports[-1]['phase'],'waiting_task')
        node.odom['follower_1'].header.stamp=NS(to_sec=lambda:0.)
        node.tick(None)
        self.assertEqual(commands[-1],[0,0,0,0]);self.assertFalse(reports[-1]['ready'])
        self.assertEqual(node.standby.stable,0)
    def test_default_adapter_remains_idle_and_launch_defaults_are_compatible(self):
        node,now,reports,commands=self.adapter(enabled=False);node.tick(None)
        self.assertEqual(commands,[[0,0,0,0]]);self.assertEqual(reports,[])
        root=ET.parse(Path(__file__).resolve().parents[1]/'launch/robot_execution.launch').getroot()
        self.assertEqual(root.find("arg[@name='hold_before_task']").get('default'),'false')
        self.assertEqual(root.find("arg[@name='stop_topic']").get('default'),'/multi_cooperate/mission/stop')

if __name__=='__main__':unittest.main()
