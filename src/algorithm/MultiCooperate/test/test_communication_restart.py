"""Communication reset must preserve the running world and execution state."""
import ast
import json
from pathlib import Path
import threading
from types import SimpleNamespace as NS
import unittest

PACKAGE=Path(__file__).resolve().parents[1]


class ExecutorRestartTests(unittest.TestCase):
    def node(self):
        tree=ast.parse((PACKAGE/'scripts/robot_executor.py').read_text(encoding='utf-8'))
        cls=next(n for n in tree.body if isinstance(n,ast.ClassDef))
        env={'SetBoolResponse':NS,'String':NS,'json':json,'rospy':NS(get_param=lambda *a: '/leader/mission/stop',
             Subscriber=lambda *a,**k:NS(unregister=lambda:None))}
        exec(compile(ast.Module(body=[cls],type_ignores=[]),'executor','exec'),env)
        node=env['ExecutorNode'].__new__(env['ExecutorNode'])
        node.lock=threading.RLock();node.current_round=None;node.pending=None;node.executor=None
        node.standby=object();node.communication_paused=False;node.command_generation=0;node.stopped=True;node.terminal_hold=False
        node.error=None;node.found=False;node.odom={'leader':object()};node.track=object()
        node.decision_sub=NS(unregister=lambda:None);node.stop_sub=NS(unregister=lambda:None)
        return node

    def test_idle_reset_blocks_old_commands_and_preserves_controller_objects(self):
        node=self.node();before=(node.odom,node.track,node.standby)
        self.assertTrue(node.communication_hold(NS(data=True)).success)
        node.decide(NS(data=json.dumps({'round_id':1})))
        node.stop(NS(data='failed'))
        self.assertIsNone(node.pending)
        self.assertTrue(node.communication_paused)
        self.assertTrue(node.communication_hold(NS(data=False)).success)
        self.assertFalse(node.stopped)
        self.assertFalse(node.communication_paused)
        self.assertEqual(before,(node.odom,node.track,node.standby))
        node.decide(NS(data=json.dumps({'round_id':1})),0)
        node.stop(NS(data='failed'),0)
        self.assertIsNone(node.pending);self.assertFalse(node.stopped)
        node.decide(NS(data=json.dumps({'round_id':1})))
        self.assertEqual(node.pending['round_id'],1)

    def test_active_or_pending_execution_is_not_reset(self):
        for field,value in [('current_round',1),('pending',{'round_id':1}),('executor',object())]:
            node=self.node();setattr(node,field,value)
            self.assertFalse(node.communication_hold(NS(data=True)).success)
            self.assertIs(getattr(node,field),value)
            self.assertTrue(node.stopped)


if __name__=='__main__':unittest.main()
