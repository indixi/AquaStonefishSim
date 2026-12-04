"""ROS-free checks of the actual adapter's watchdog callback."""
import ast
from pathlib import Path
from types import SimpleNamespace as NS
import threading
import unittest

class TaskNodeTests(unittest.TestCase):
    def test_missing_camera_readiness_has_finite_startup_timeout(self):
        source=Path(__file__).resolve().parents[1]/"scripts/task_comm_node.py"
        tree=ast.parse(source.read_text(encoding="utf-8"))
        cls=next(n for n in tree.body if isinstance(n,ast.ClassDef))
        env={"time":NS(monotonic=lambda:121.)}
        exec(compile(ast.Module(body=[cls],type_ignores=[]),"<task-adapter>","exec"),env)
        node=env["TaskCommNode"].__new__(env["TaskCommNode"])
        node.lock=threading.RLock();node.ready=False;node.ready_since=None;node.last_link_state=None
        node.startup_deadline=120.;node.last_publish=121.;node.current_request=None
        failures=[]
        session=NS(state="idle",pending=None,drain_requests=lambda:[])
        def fail(reason):session.state="failed";failures.append(reason)
        session.fail=fail;node.session=session
        node.tick(None)
        self.assertEqual(session.state,"failed")
        self.assertIn("startup",failures[0])

if __name__=="__main__":unittest.main()
