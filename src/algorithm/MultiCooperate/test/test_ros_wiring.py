"""Exercise callback lifecycle without importing a ROS installation."""
import ast
import math
from pathlib import Path
import threading
from types import SimpleNamespace as NS
import unittest
import xml.etree.ElementTree as ET

PACKAGE=Path(__file__).resolve().parents[1]

class WiringTests(unittest.TestCase):
    def completed_node(self, arrived_before_stop=True, stop_reason="complete"):
        tree=ast.parse((PACKAGE/"scripts/robot_executor.py").read_text(encoding="utf-8"))
        cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=="ExecutorNode")
        stamp=NS(to_sec=lambda:1.0)
        now=[1.1]
        logs=[]
        ros=NS(Time=NS(now=lambda:NS(to_sec=lambda:now[0])),logerr_throttle=lambda *a:None,loginfo=lambda *a:logs.append(a))
        env={"rospy":ros,"math":math,"state":lambda msg:([0.,0.,2.,0.],[.1,0.])}
        exec(compile(ast.Module(body=[cls],type_ignores=[]),"<executor-test>","exec"),env)
        node=env["ExecutorNode"].__new__(env["ExecutorNode"])
        node.lock=threading.RLock();node.arrived=arrived_before_stop;node.stopped=False;node.terminal_hold=False
        node.motion_logged=False;node.return_logged=False;node.found=False;node.logs=logs
        node.stop(NS(data=stop_reason));node.current_round=1;node.pending=None;node.error=None
        node.rendezvous_id=1;node.search_regions={1};node.found_regions=set()
        node.name="a";node.names=["a"];node.odom={"a":NS(header=NS(stamp=stamp))}
        node.last_time=1.05;node.last_status=1.1
        commands=[];calls=[]
        def update(*args):
            calls.append(args)
            return dict(velocity=[.2,0,0,0],phase="docking",arrived=len(calls)>1)
        node.executor=NS(update=update);node.publish_velocity=lambda v,p,t:commands.append(v)
        return node, now, calls, commands

    def test_completed_robot_keeps_correcting_after_disturbance(self):
        node, now, calls, commands = self.completed_node()
        node.tick(None)
        self.assertFalse(node.arrived)
        now[0]=1.15;node.tick(None)
        self.assertEqual(len(calls),2)
        self.assertTrue(node.arrived)
        self.assertTrue(all(v[0]>.0 for v in commands))

    def test_completion_message_after_drift_still_holds_berth(self):
        node, now, calls, commands = self.completed_node(arrived_before_stop=False)
        node.tick(None)
        self.assertEqual(len(calls), 1)
        self.assertGreater(commands[-1][0], 0)

    def test_failure_stop_does_not_advance_route(self):
        node, now, calls, commands = self.completed_node(stop_reason="failed")
        node.tick(None)
        self.assertEqual(calls, [])
        self.assertEqual(commands, [[0,0,0,0]])

    def test_motion_and_return_logs_are_once_per_round(self):
        node,now,_,_=self.completed_node()
        node.stopped=False
        node.tick(None)
        now[0]=1.15;node.tick(None)
        now[0]=1.2;node.tick(None)
        self.assertEqual(len(node.logs),2)
        self.assertIn('[开始移动]',node.logs[0][0])
        self.assertIn('[返回汇合点]',node.logs[1][0])

    def test_launch_resources_and_isolation(self):
        root=ET.parse(PACKAGE/"launch/mission.launch").getroot()
        self.assertEqual(root.find("param[@name='use_sim_time']").get("value"),"false")
        command=root.find("param[@name='/multi_cooperate/prepared_scene_id']").get("command")
        self.assertIn("--dynamic",command)
        robot=ET.parse(PACKAGE/"launch/robot_execution.launch").getroot()
        for name in ("cascaded_pid_tracker","allocator"):
            node=robot.find(".//node[@name='"+name+"']")
            self.assertEqual(node.find("remap[@from='/controller/generalized_force']").get("to"),"/$(arg robot)/controller/generalized_force")
        for f in (PACKAGE/"launch").glob("*.launch"):
            for node in ET.parse(f).getroot().iter("node"):
                if node.get("pkg")=="multi_cooperate":
                    self.assertTrue((PACKAGE/"scripts"/node.get("type")).exists())

if __name__=="__main__":unittest.main()
