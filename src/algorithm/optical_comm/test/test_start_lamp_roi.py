"""Learn the transmitting lamp from real hue masks, excluding static green clutter."""
import unittest
import numpy as np
from optical_comm.vision.hue import HueClassifier
from optical_comm.vision.lamp_roi import StartLampROI
from optical_comm.vision.presence import ColorPresence
from optical_comm.codecs import make_codec
from optical_comm.physical.link import Receiver,Timing
from optical_comm.protocol.frame import Frame,FrameCodec,Kind
from multi_cooperate.scenario_helpers.signals import ScenarioSignals


class StartLampROITest(unittest.TestCase):
    def image(self,color):
        image=np.zeros((32,48,3),dtype=np.uint8)
        image[2:12,2:12]=(0,180,0)  # changed green scenery overwhelms a small lamp
        if color!='OFF':image[20:23,30:33]=(220,0,0) if color=='BLUE' else (0,220,0)
        return image

    def test_learned_lamp_separates_off_and_green_from_green_clutter(self):
        detector=HueClassifier(background_frames=1,min_pixels=4)
        detector.classify(np.zeros((32,48,3),dtype=np.uint8))
        roi=StartLampROI(min_pixels=4)
        for i,color in enumerate(('BLUE','BLUE','GREEN','GREEN','BLUE','BLUE')):
            detector.classify(self.image(color));roi.observe(detector.symbol_image,i*.1)
        self.assertTrue(roi.lock(.6))
        presence=ColorPresence(min_pixels=4)
        for color,wanted in (('OFF',()),('GREEN',('GREEN',)),('OFF',())):
            observation=detector.classify(self.image(color))
            self.assertEqual(observation.symbol,'GREEN')  # old whole-image auxiliary input
            self.assertEqual(presence.classify(roi.counts(detector.symbol_image)),wanted)

    def test_constant_color_stale_history_and_resize_cannot_lock_lamp(self):
        roi=StartLampROI(min_pixels=4)
        green=np.zeros((12,12),dtype=np.uint8);green[4:7,4:7]=2
        blue=np.zeros_like(green);blue[4:7,4:7]=1
        roi.observe(green,0);roi.observe(green,.1)
        self.assertFalse(roi.lock(.2))
        roi.observe(blue,20.)
        self.assertFalse(roi.lock(20.1))
        roi.observe(green,20.2);self.assertTrue(roi.lock(20.3))
        roi.observe(np.zeros((13,12),dtype=np.uint8),20.4)
        self.assertFalse(roi.ready)

    def test_frozen_roi_tolerates_small_shift_but_excludes_remote_green(self):
        roi=StartLampROI(min_pixels=4)
        for i,c in enumerate((1,2)):
            mask=np.zeros((32,48),dtype=np.uint8);mask[20:23,30:33]=c
            roi.observe(mask,i*.2)
        self.assertTrue(roi.lock(.4))
        shifted=np.zeros_like(mask);shifted[21:24,31:34]=2;shifted[1:12,1:12]=2
        self.assertEqual(roi.counts(shifted),{'BLUE':0,'GREEN':9})
        roi.reset();self.assertFalse(roi.ready)

    def test_two_cameras_decode_task_then_same_start_despite_asymmetric_green_clutter(self):
        codec=make_codec('hue_1bit');frames=FrameCodec(8,8);timing=Timing()
        for fps in (19,25,30):
            starts=[]
            for identity in (2,3):
                detector=HueClassifier(background_frames=1,min_pixels=4)
                background=np.zeros((32,48,3),dtype=np.uint8);background[2:12,2:12]=(0,50,0)
                detector.classify(background)
                roi=StartLampROI(4);presence=ColorPresence(4);receiver=Receiver(codec,frames,timing)
                target=Frame(Kind.WRITE,identity,'001101001101001101001101')
                sequence=('OFF','BLUE','OFF','BLUE','OFF')+codec.encode(frames.encode(target))+('OFF',)
                helper=ScenarioSignals(identity);whole_image_helper=ScenarioSignals(identity)
                decoded=[];events=[];old_events=[]
                for tick in range(15*fps):
                    now=tick/fps
                    slot=int((now-1.)/.2) if now>=1. else -1
                    symbol=sequence[slot] if 0<=slot<len(sequence) else 'OFF'
                    if 12.4<=now<13.2:symbol='GREEN'
                    image=background.copy()
                    if identity==2 and now>=11.5:image[2:12,2:12]=(0,180,0)
                    if symbol!='OFF':image[20:23,30:33]=(220,0,0) if symbol=='BLUE' else (0,220,0)
                    observation=detector.classify(image);roi.observe(detector.symbol_image,now)
                    if not decoded:
                        frame=receiver.observe(now,observation.symbol,observation.confidence)
                        if frame is not None:
                            decoded.append(frame);self.assertTrue(roi.lock(now))
                            helper.update(1,'armed',True,now);whole_image_helper.update(1,'armed',True,now)
                    if decoded:
                        helper.observe(presence.classify(roi.counts(detector.symbol_image)),now)
                        whole_image_helper.observe(presence.classify(detector.pixel_counts),now)
                        for event in helper.drain_events():events.append((event,now))
                        old_events.extend(whole_image_helper.drain_events())
                self.assertEqual(decoded,[target])
                self.assertEqual([event for event,_ in events],['START'])
                self.assertEqual(old_events,[] if identity==2 else ['START'])
                starts.append(events[0][1])
            self.assertLess(abs(starts[0]-starts[1]),.2)


if __name__=='__main__':unittest.main()
