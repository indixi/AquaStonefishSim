"""Exercise actual ROS-adapter readiness without importing ROS."""
import ast
import math
from pathlib import Path
import threading
from types import SimpleNamespace as NS
import unittest

class ExposureReadinessTest(unittest.TestCase):
    def node(self):
        path=Path(__file__).resolve().parents[1]/"src/optical_comm/ros_bridge.py"
        tree=ast.parse(path.read_text(encoding="utf-8"))
        cls=next(n for n in tree.body if isinstance(n,ast.ClassDef))
        env={"math":math}
        exec(compile(ast.Module(body=[cls],type_ignores=[]),"<optical-adapter>","exec"),env)
        node=env["OpticalCommNode"].__new__(env["OpticalCommNode"])
        node.lock=threading.RLock();node.led=NS(ready=True);node.vision=NS(ready=True,reset_background=lambda:None)
        node.clock=NS(now=lambda:10);node._settle_until=0
        node.expected_exposure_ev=-2.;node.applied_exposure_ev=None
        return node
    def test_requested_exposure_must_be_confirmed_by_camera(self):
        node=self.node()
        self.assertFalse(node.ready)
        node._exposure(NS(data=0.));self.assertFalse(node.ready)
        node._exposure(NS(data=-2.));self.assertTrue(node.ready)
        node._exposure(NS(data=float("nan")));self.assertFalse(node.ready)
    def test_legacy_camera_without_exposure_request_remains_supported(self):
        node=self.node();node.expected_exposure_ev=None
        self.assertTrue(node.ready)

if __name__=="__main__":unittest.main()
