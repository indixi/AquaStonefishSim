"""Exercise the ROS adapter with real classifiers, lamp policy and receiver."""
import ast
from dataclasses import asdict
import json
import math
from pathlib import Path
import threading
from types import SimpleNamespace as NS
import unittest

import numpy as np

from optical_comm.auxiliary import AuxiliaryLights
from optical_comm.codecs import make_codec
from optical_comm.physical.link import Receiver, Timing
from optical_comm.protocol.frame import FrameCodec,Frame,Kind
from optical_comm.vision.hue import HueClassifier
from optical_comm.vision.presence import ColorPresence
from optical_comm.vision import make_classifier
from optical_comm.vision.lamp_roi import StartLampROI


class AuxiliaryAdapterTest(unittest.TestCase):
    def node(self, enabled=True):
        path = Path(__file__).resolve().parents[1] / 'src/optical_comm/ros_bridge.py'
        tree = ast.parse(path.read_text(encoding='utf-8'))
        cls = next(item for item in tree.body if isinstance(item, ast.ClassDef))
        env = dict(math=math, json=json, asdict=asdict)
        exec(compile(ast.Module(body=[cls], type_ignores=[]), '<adapter>', 'exec'), env)
        node = env['OpticalCommNode'].__new__(env['OpticalCommNode'])
        self.monotonic = 10.
        self.ros_time = 100.
        self.aux_messages = []
        node.lock = threading.RLock()
        node.clock = NS(now=lambda: self.monotonic)
        node.ros = NS(Time=NS(now=lambda: NS(to_sec=lambda: self.ros_time)),
                      logwarn_throttle=lambda *args: None)
        node.scene_auxiliary = enabled
        node.receiver_enabled = True
        node.expected_exposure_ev = node.applied_exposure_ev = None
        node._last_image_at = node._last_camera_stamp = None
        node._image_count = 0
        node._image_window_start = self.monotonic
        node._camera_fps = 0.
        node._settle_until = 0.
        node._last_observation = self.monotonic
        node._last_symbol = 'UNKNOWN'
        node.led = NS(ready=True)
        node.tx = NS(busy=False)
        node.vision = HueClassifier(background_frames=1, min_pixels=4)
        node.vision.classify(np.zeros((8, 8, 3), dtype=np.uint8))
        node.aux_vision = HueClassifier(background_frames=1, min_pixels=4)
        node._aux_shape = None
        node.presence = ColorPresence()
        node.aux = AuxiliaryLights() if enabled else None
        node.String = lambda **kwargs: NS(**kwargs)
        node.aux_observations = NS(publish=lambda msg: self.aux_messages.append(json.loads(msg.data)))
        node.observations = NS(publish=lambda msg: None)
        node.rx = Receiver(make_codec('hue_1bit'), FrameCodec(), Timing())
        node.cv = NS(imgmsg_to_cv2=lambda msg, **kwargs: msg.image)
        node.CvBridgeError = RuntimeError
        node._publish_debug = lambda *args: None
        return node

    def image(self, stamp=100., color='BLUE'):
        sample = np.zeros((8, 8, 3), dtype=np.uint8)
        sample[2:4, 2:4] = {'BLUE': (200, 0, 0), 'GREEN': (0, 200, 0), 'OFF': (0, 0, 0)}[color]
        return NS(header=NS(stamp=NS(to_sec=lambda: stamp)), image=sample)

    def configured_vision(self,node):
        # Execute the real constructor's vision configuration with ROS params stubbed.
        source=Path(__file__).resolve().parents[1]/'src/optical_comm/ros_bridge.py'
        cls=next(n for n in ast.parse(source.read_text(encoding='utf-8')).body if isinstance(n,ast.ClassDef))
        init=next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name=='__init__')
        def assigns(n,name):
            return isinstance(n,ast.Assign) and any(isinstance(t,ast.Attribute) and t.attr==name for t in n.targets)
        begin=next(i for i,n in enumerate(init.body) if assigns(n,'vision_mode'))
        end=next(i for i,n in enumerate(init.body) if assigns(n,'vision'))
        params={'~vision_mode':'hue','~codec':'hue_1bit','~hue_vision':{'background_frames':1,'min_pixels':4}}
        node.codec=make_codec('hue_1bit')
        env=dict(self=node,rospy=NS(get_param=lambda key,default=None:params.get(key,default)),
                 HueClassifier=HueClassifier,ColorPresence=ColorPresence,make_classifier=make_classifier)
        exec(compile(ast.Module(body=init.body[begin:end+1],type_ignores=[]),'<vision-init>','exec'),env)

    def test_scene_mode_does_not_turn_static_blue_background_into_signal(self):
        node=self.node();self.configured_vision(node)
        background=np.zeros((8,8,3),dtype=np.uint8);background[:3,:]=(80,0,0)
        node.vision.classify(background)
        self.assertEqual(node.vision.classify(background).symbol,'OFF')
        lit=background.copy();lit[5:7,5:7]=(0,200,0)
        self.assertEqual(node.vision.classify(lit).symbol,'GREEN')

    def test_auxiliary_uses_same_background_and_only_one_classification(self):
        node=self.node();background=np.zeros((8,8,3),dtype=np.uint8);background[:3,:]=(80,0,0)
        node.vision.reset_background();node.vision.classify(background)
        node.aux.accept(dict(mode='listen',key='round-1'),self.monotonic)
        calls=[]
        for classifier in (node.vision,node.aux_vision):
            original=classifier.classify
            classifier.classify=lambda img,original=original:(calls.append(1),original(img))[1]
        msg=self.image(color='OFF');msg.image=background.copy();msg.image[5:7,5:7]=(0,200,0)
        node._image(msg)
        self.assertEqual(self.aux_messages[-1]['colors'],['GREEN'])
        self.assertEqual(len(calls),1)

    def test_full_task_sync_and_payload_survive_static_blue_background(self):
        node=self.node();self.configured_vision(node)
        background=np.zeros((8,8,3),dtype=np.uint8);background[:3,:]=(80,0,0)
        node.vision.classify(background)
        codec=make_codec('hue_1bit');frames=FrameCodec(8,8);timing=Timing()
        rx=Receiver(codec,frames,timing);wanted=Frame(Kind.WRITE,2,'001101001101001101001101')
        sequence=('OFF',)+(codec.sync_symbol,'OFF')*timing.preamble_pairs+codec.encode(frames.encode(wanted))+('OFF',)
        received=[]
        for i in range(360):
            now=i/30.;slot=int((now-1)/timing.period) if now>=1 else -1
            symbol=sequence[slot] if 0<=slot<len(sequence) else 'OFF'
            image=background.copy()
            if symbol!='OFF':image[5:7,5:7]=(200,0,0) if symbol=='BLUE' else (0,200,0)
            observation=node.vision.classify(image)
            frame=rx.observe(now,observation.symbol,observation.confidence)
            if frame:received.append(frame)
        self.assertEqual(received,[wanted])
        self.assertEqual(rx.errors,0)

    def test_scene_readiness_requires_recent_accepted_camera_frame(self):
        node = self.node()
        self.assertFalse(node.ready)
        node._image(self.image())
        self.assertTrue(node.ready)
        self.monotonic = 10.49
        self.assertTrue(node.ready)
        self.monotonic = 10.5
        self.assertFalse(node.ready)

    def test_stale_duplicate_future_and_invalid_frames_do_not_refresh_evidence(self):
        node = self.node()
        node.aux.accept(dict(mode='listen', key='round-1'), self.monotonic)
        node._image(self.image())
        self.assertEqual(len(node.rx.history), 1)
        self.assertEqual(len(self.aux_messages), 1)
        self.monotonic = 10.6
        self.ros_time = 100.6
        for stamp in (100., 100.1, 101., 0., float('nan'), float('inf')):
            with self.subTest(stamp=stamp):
                node._image(self.image(stamp))
                self.assertEqual(node._last_image_at, 10.)
                self.assertEqual(len(node.rx.history), 1)
                self.assertEqual(len(self.aux_messages), 1)
                self.assertFalse(node.ready)
        node._image(self.image(100.6))
        self.assertTrue(node.ready)
        self.assertEqual(len(node.rx.history), 2)
        self.assertEqual(len(self.aux_messages), 2)

    def test_duplicate_recent_stamp_does_not_count_as_another_sample(self):
        node = self.node()
        node._image(self.image())
        self.monotonic = 10.04
        self.ros_time = 100.04
        node._image(self.image())
        self.assertEqual(len(node.rx.history), 1)
        self.assertEqual(node._last_image_at, 10.)
        node._image(self.image(100.04))
        self.assertEqual(len(node.rx.history), 2)

    def test_beacon_monitors_auxiliary_but_data_sampling_waits_for_listen(self):
        node = self.node()
        node.aux.accept(dict(mode='beacon', color='GREEN', key='round-1'), self.monotonic)
        node._image(self.image())
        self.assertEqual(self.aux_messages[-1]['colors'], ['BLUE'])
        self.assertEqual(node._last_symbol, 'BLUE')
        self.assertEqual(len(node.rx.history), 0)
        node.aux.accept(dict(mode='listen', key='round-1-listen'), self.monotonic)
        self.monotonic = 10.04
        self.ros_time = 100.04
        node._image(self.image(100.04))
        self.assertEqual(len(node.rx.history), 1)
        self.assertEqual(node.rx.history[-1][1], 'BLUE')

    def test_legacy_mode_keeps_existing_readiness_and_sampling(self):
        node = self.node(enabled=False)
        self.assertTrue(node.ready)
        node._image(self.image(0.))
        node._image(self.image(0.))
        self.assertEqual(len(node.rx.history), 2)
        self.monotonic = 20.
        self.assertTrue(node.ready)

    def test_disabled_data_gate_keeps_auxiliary_camera_evidence_available(self):
        node = self.node()
        node.receiver_enabled = False
        node.aux.accept(dict(mode='listen', key='round-1'), self.monotonic)
        node._image(self.image())
        self.assertEqual(self.aux_messages[-1]['colors'], ['BLUE'])
        self.assertEqual(node._last_image_at, 10.)
        self.assertTrue(node.vision.ready)  # reuse the calibrated berth background, do not relearn lit beacons
        self.assertFalse(node.ready)
        self.assertEqual(len(node.rx.history), 0)

    def test_own_sync_transmission_cannot_become_received_evidence(self):
        node = self.node()
        node.aux.accept(dict(mode='sync', key='round-1',period=.2,pairs=3), self.monotonic)
        node._image(self.image())
        self.assertEqual(self.aux_messages, [])
        self.assertEqual(len(node.rx.history), 0)
        self.assertEqual(node._last_symbol, 'UNKNOWN')

    def test_local_completion_event_follows_actual_auxiliary_output_once(self):
        node=self.node();events=[]
        node.vehicle='leader';node.ros.loginfo=lambda *args:None
        node._publish_event=lambda *args,**kwargs:events.append((args,kwargs))
        command=dict(mode='pulse',key='1:pulse',off_seconds=.3,green_seconds=.45,tail_seconds=.2)
        node.aux.accept(command,10.,not_before=10.6)
        node._aux_output(10.4,'OFF')
        node.aux.accept(command,10.9)
        node._aux_output(11.,'GREEN')
        self.assertEqual(events,[])
        node._aux_output(11.56,'OFF');node._aux_output(11.6,'OFF')
        self.assertEqual(events,[(('AUXILIARY_SENT',),dict(request_id='1:pulse',detail='pulse'))])

    def test_start_uses_frozen_roi_but_data_and_arrival_keep_full_frame(self):
        node=self.node();node.start_roi=StartLampROI(4)
        background=np.zeros((24,24,3),dtype=np.uint8)
        node.vision.reset_background();node.vision.classify(background)
        for i,color in enumerate((1,2)):
            display=np.zeros((24,24),dtype=np.uint8);display[2:4,2:4]=color
            node.start_roi.observe(display,9.+i*.2)
        self.assertTrue(node.start_roi.lock(9.4))
        node.aux.accept(dict(mode='listen',purpose='start',key='1:listen'),10.)
        msg=self.image();msg.image=background.copy();msg.image[15:20,15:20]=(0,200,0)
        node._image(msg)
        self.assertEqual(node._last_symbol,'GREEN')  # unchanged ordinary data classifier
        self.assertEqual(self.aux_messages[-1]['colors'],[])
        self.assertEqual(self.aux_messages[-1]['counts']['GREEN'],0)
        self.assertEqual(self.aux_messages[-1]['full_counts']['GREEN'],25)
        node.aux.accept(dict(mode='listen',key='1:listen'),10.04)
        self.monotonic=10.04;self.ros_time=100.04
        msg.header.stamp=NS(to_sec=lambda:100.04);node._image(msg)
        self.assertEqual(self.aux_messages[-1]['colors'],['GREEN'])
        self.assertEqual(self.aux_messages[-1]['source'],'full_frame')

    def test_successfully_decoded_addressed_task_locks_roi_before_start_listen(self):
        node=self.node();node.start_roi=StartLampROI(4);node.node_id=2;node.vehicle='follower_1'
        node.turnaround=.6;node._next_tx_at=0.;received=[]
        node.protocol=NS(receive=lambda frame,now:received.append(frame));node._flush=lambda:None
        node.ros.loginfo=lambda *args:None;node.ros.logwarn=lambda *args:None
        codec=make_codec('hue_1bit');frames=FrameCodec(8,8)
        node.rx=Receiver(codec,frames,Timing())
        wanted=Frame(Kind.WRITE,2,'001101001101001101001101')
        sequence=('OFF','BLUE','OFF','BLUE','OFF')+codec.encode(frames.encode(wanted))+('OFF',)
        for tick in range(345):
            t=tick/30.;self.monotonic=10.+t;self.ros_time=100.+t
            slot=int((t-1.)/.2) if t>=1. else -1
            symbol=sequence[slot] if 0<=slot<len(sequence) else 'OFF'
            node._image(self.image(self.ros_time,color=symbol))
        self.assertEqual(received,[wanted])
        self.assertTrue(node.start_roi.ready)
        self.assertEqual(node.start_roi.support_pixels,4)
        self.assertEqual(node.aux.command['mode'],'off')

    def test_unlocked_camera_frames_cannot_train_background_or_decode(self):
        node=self.node();node.require_exposure_lock=True;node.exposure_locked=False
        node.vision.reset_background()
        node._image(self.image(color='GREEN'))
        self.assertEqual(node.vision._count,0)
        self.assertEqual(len(node.rx.history),0)
        self.assertFalse(node.ready)
        node._exposure_locked(NS(data=True))
        self.monotonic=10.04;self.ros_time=100.04
        node._image(self.image(100.04,color='OFF'))
        self.assertEqual(node.vision._count,1)
        self.assertTrue(node.ready)


if __name__ == '__main__':
    unittest.main()
