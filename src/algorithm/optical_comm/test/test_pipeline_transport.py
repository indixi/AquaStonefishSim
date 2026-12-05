"""One-way START delivery and robot-local receive gating."""
import ast
import math
from pathlib import Path
import threading
from types import SimpleNamespace as NS
import unittest
import numpy as np
from optical_comm.protocol.frame import Frame,Kind
from optical_comm.protocol.state_machine import Protocol


class PipelineTransportTest(unittest.TestCase):
    def test_send_finishes_after_one_frame_without_ack(self):
        node=Protocol('leader',1,max_payload_bits=255,ack_after_accept=True)
        node.submit_unconfirmed(2,'110000001','start-1-2',0)
        self.assertEqual(node.state,'SENDING')
        self.assertEqual(node.peer_id,2)
        with self.assertRaises(ValueError):node.submit('READ',3,request_id='other')
        with self.assertRaises(ValueError):node.submit_unconfirmed(3,'1','other')
        frame=node.pop_tx();self.assertEqual(frame,Frame(Kind.WRITE,2,'110000001'))
        node.tx_done(frame,10)
        events=node.drain_events()
        self.assertEqual([(e.kind,e.request_id,e.peer_id) for e in events],[('SEND_COMPLETED','start-1-2',2)])
        self.assertEqual(node.state,'IDLE');node.tick(100)
        self.assertEqual(node.drain_tx(),[]);self.assertEqual(node.drain_events(),[])

    def test_unconfirmed_failure_and_abort_preserve_request_identity(self):
        for mode in ('failed','abort'):
            node=Protocol('leader',1,max_payload_bits=255)
            node.submit_unconfirmed(3,'1','go',0);frame=node.pop_tx()
            if mode=='failed':node.tx_failed(frame,1,'deadline')
            else:node.abort('disabled')
            events=[e for e in node.drain_events() if e.kind=='FAILED']
            self.assertEqual([(e.request_id,e.peer_id) for e in events],[('go',3)])
            self.assertEqual(node.state,'IDLE');self.assertEqual(node.drain_tx(),[])
            node.tick(100);self.assertEqual(node.drain_events(),[])

    def test_silent_acceptance_does_not_transmit_ack(self):
        node=Protocol('follower',2,max_payload_bits=255,ack_after_accept=True)
        node.receive(Frame(Kind.WRITE,2,'110000001'),0)
        event=node.drain_events()[0]
        node.accept_write(event.request_id,.1,ack=False)
        self.assertEqual(node.state,'IDLE');self.assertEqual(node.drain_tx(),[])
        with self.assertRaises(ValueError):node.accept_write(event.request_id,.2,ack=False)

    def test_regular_pending_blocks_oneway(self):
        node=Protocol('leader',1)
        node.submit('WRITE',2,'1','task')
        with self.assertRaises(ValueError):node.submit_unconfirmed(2,'1','go')
        with self.assertRaises(ValueError):Protocol('follower',2).submit_unconfirmed(3,'1','go')


class ReceiveGateTest(unittest.TestCase):
    def node(self):
        tree=ast.parse((Path(__file__).resolve().parents[1]/'src/optical_comm/ros_bridge.py').read_text(encoding='utf-8'))
        cls=next(n for n in tree.body if isinstance(n,ast.ClassDef));env={'math':math}
        exec(compile(ast.Module(body=[cls],type_ignores=[]),'<adapter>','exec'),env)
        node=env['OpticalCommNode'].__new__(env['OpticalCommNode'])
        calls=[]
        node.vehicle='follower_1';node.ros=NS(logwarn=lambda *a:calls.append('warning'))
        node.lock=threading.RLock();node.clock=NS(now=lambda:10.)
        node.controlled_receiver=True;node.receiver_enabled=True
        node.expected_exposure_ev=None;node.applied_exposure_ev=None
        node._settle_until=0;node._next_tx_at=0;node._was_ready=True
        node._active_frame=object();node._last_symbol='BLUE'
        node.vision=NS(ready=True,reset_background=lambda:calls.append('background'),
                       classify=lambda image:(_ for _ in ()).throw(AssertionError('disabled classifier called')))
        node.led=NS(ready=True,set_symbol=lambda *a,**k:calls.append('off'))
        node.tx=NS(busy=True,abort=lambda:calls.append('abort_tx'))
        node.rx=NS(reset=lambda:calls.append('reset_rx'))
        node.protocol=NS(state='IDLE',abort=lambda reason:calls.append('abort_protocol'))
        node._flush=lambda:calls.append('flush')
        return node,calls

    def test_disable_aborts_and_reenable_resets_background_once(self):
        node,calls=self.node();self.assertTrue(node.ready)
        node._receive_enabled(NS(data=False))
        self.assertFalse(node.ready);self.assertIsNone(node._active_frame)
        self.assertIn('abort_tx',calls);self.assertIn('abort_protocol',calls);self.assertIn('off',calls)
        calls.clear();node._receive_enabled(NS(data=True))
        self.assertEqual(calls.count('background'),1);self.assertIn('reset_rx',calls)
        self.assertFalse(node.ready) # short settling window before rebuilding background
        node._receive_enabled(NS(data=True));self.assertEqual(calls.count('background'),1)

    def test_scene_return_keeps_calibrated_berth_background(self):
        node,calls=self.node();node.scene_auxiliary=True
        node._receive_enabled(NS(data=False));calls.clear()
        node._receive_enabled(NS(data=True))
        self.assertNotIn('background',calls)
        self.assertIn('reset_rx',calls)

    def test_disabled_image_updates_freshness_without_background_learning(self):
        node,_=self.node();node.receiver_enabled=False
        node._last_image_at=None;node._image_count=0;node._image_window_start=10.;node._camera_fps=0
        node.cv=NS(imgmsg_to_cv2=lambda *a,**k:np.zeros((3,3,3),dtype=np.uint8))
        node.CvBridgeError=RuntimeError;labels=[]
        node._publish_debug=lambda msg,image,now,label,*a:labels.append(label)
        node._image(NS())
        self.assertEqual(labels,['RX_DISABLED']);self.assertEqual(node._last_image_at,10.)

    def test_legacy_nodes_ignore_receive_gate(self):
        node,calls=self.node();node.controlled_receiver=False
        node._receive_enabled(NS(data=False))
        self.assertTrue(node.receiver_enabled);self.assertEqual(calls,[])

    def test_silent_acceptance_adapter_confirms_only_after_consuming_token(self):
        node,_=self.node();node.protocol=Protocol('follower',2,ack_after_accept=True)
        node.protocol.receive(Frame(Kind.WRITE,2,'1'),9.)
        token=node.protocol.drain_events()[0].request_id;published=[]
        node._publish_event=lambda kind,request_id='',peer=0,**kw:published.append((kind,request_id,peer,node.protocol.state))
        node._request(NS(operation=6,request_id=token,bits='',peer_id=1))
        self.assertEqual(published,[('WRITE_ACCEPTED_SILENT',token,1,'IDLE')])
        self.assertEqual(node.protocol.drain_tx(),[])
        node._request(NS(operation=6,request_id=token,bits='',peer_id=1))
        self.assertEqual([p[0] for p in published],['WRITE_ACCEPTED_SILENT','REJECTED'])

if __name__=='__main__':unittest.main()
