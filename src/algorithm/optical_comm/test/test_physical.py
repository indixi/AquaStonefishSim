import unittest
import numpy as np
from optical_comm.codecs import BlueGreen2BitCodec,BlueLevel1BitCodec,Hue1BitCodec
from optical_comm.protocol.frame import Frame,Kind,FrameCodec
from optical_comm.physical.link import Timing,Transmitter,Receiver
from optical_comm.vision.color_brightness import ColorBrightnessClassifier

PIXELS={"OFF":(12,12,12),"BLUE_HIGH":(245,55,5),"BLUE_LOW":(95,22,2),
        "GREEN_HIGH":(20,245,5),"GREEN_LOW":(8,95,2)}

def image(symbol):
    value=np.full((12,12,3),12,dtype=np.uint8)
    if symbol!="OFF": value[3:9,3:9]=PIXELS[symbol]
    return value

class PhysicalTest(unittest.TestCase):
    def test_sync_rejection_reports_blue_in_the_off_slot(self):
        rx=Receiver(Hue1BitCodec(),FrameCodec(),Timing())
        for i in range(110):
            rx.observe(i*.01,'OFF' if i<20 else 'BLUE',1.0)
        detail=rx.last_sync_rejection
        self.assertEqual(detail['slot_index'],1)
        self.assertEqual(detail['expected'],'NON_SYNC')
        self.assertEqual(detail['reason'],'pattern_mismatch')
        self.assertEqual(detail['matching_fraction'],0)
        self.assertGreaterEqual(detail['counts']['BLUE'],2)
        self.assertEqual(rx.frames_received,0)
        self.assertEqual(rx.errors,0)
        rx.reset()
        self.assertEqual(rx.last_sync_rejection,detail)

    def test_sync_rejection_reports_insufficient_camera_samples(self):
        rx=Receiver(Hue1BitCodec(),FrameCodec(),Timing())
        for t,symbol in ((0,'OFF'),(.2,'BLUE'),(.99,'OFF')):
            rx.observe(t,symbol,1.0)
        detail=rx.last_sync_rejection
        self.assertEqual(detail['slot_index'],0)
        self.assertEqual(detail['expected'],'BLUE')
        self.assertEqual(detail['reason'],'insufficient_samples')
        self.assertEqual(detail['samples'],1)

    def test_waveform_is_guard_preamble_data_guard(self):
        codec=BlueGreen2BitCodec();frames=FrameCodec()
        for pairs,guard in ((2,1),(3,2)):
            timing=Timing(period=.2,preamble_pairs=pairs,guard_symbols=guard)
            tx=Transmitter(codec,frames,timing)
            frame=Frame(Kind.WRITE,2,"10110010")
            tx.start(frame,0)
            slots=int(round(tx.duration(frame)/.2))
            states={}
            for i in range(slots*10):  # 50 Hz like the ROS timer
                states[i*.02]=tx.step(i*.02)[0]
            seen=[states[min(states,key=lambda t:abs(t-(k*.2+.1)))] for k in range(slots)]
            data=list(codec.encode(frames.encode(frame)))
            self.assertEqual(seen,["OFF"]*guard+["BLUE_HIGH","OFF"]*pairs+data+["OFF"]*guard)
            self.assertAlmostEqual(tx.duration(frame),(2*guard+2*pairs+10)*.2)

    def test_image_round_trip_with_unrelated_receiver_clock(self):
        for codec in (BlueGreen2BitCodec(),BlueLevel1BitCodec()):
            for pairs in (2,3):
                frames=FrameCodec()
                timing=Timing(period=.12,min_samples=2,preamble_pairs=pairs)
                tx=Transmitter(codec,frames,timing)
                rx=Receiver(codec,frames,timing)
                vision=ColorBrightnessClassifier(background_frames=3,min_pixels=4)
                for i in range(3): vision.classify(image("OFF"))
                target=Frame(Kind.WRITE,3,"000000001111101")
                tx.start(target,10)
                recovered=[]
                t=9.8
                while t<10+tx.duration(target)+.5:
                    state,finished=tx.step(t)
                    observation=vision.classify(image(state))
                    frame=rx.observe(t+1234,observation.symbol,observation.confidence)
                    if frame: recovered.append(frame)
                    t+=.015
                self.assertEqual(recovered,[target])

    def test_unknown_samples_do_not_invent_bits(self):
        codec=BlueGreen2BitCodec();frames=FrameCodec();timing=Timing(period=.1,min_samples=2)
        tx=Transmitter(codec,frames,timing);rx=Receiver(codec,frames,timing)
        target=Frame(Kind.WRITE,2,"111000")
        tx.start(target,0)
        output=[]
        for i in range(1500):
            t=i*.01;symbol,_=tx.step(t)
            if .6<t<.9:symbol="UNKNOWN"
            frame=rx.observe(t,symbol,1)
            if frame:output.append(frame)
        self.assertEqual(output,[])

    def test_single_blue_flash_is_not_taken_as_preamble(self):
        codec=BlueGreen2BitCodec();frames=FrameCodec();timing=Timing(period=.1)
        rx=Receiver(codec,frames,timing)
        for i in range(300):
            t=i*.01
            symbol="BLUE_HIGH" if 1.0<=t<1.1 else ("GREEN_HIGH" if t>=1.2 else "OFF")
            self.assertIsNone(rx.observe(t,symbol,1))
        self.assertIsNone(rx.body_start)

    def test_late_scheduler_aborts_instead_of_skipping_symbols(self):
        codec=BlueGreen2BitCodec();frames=FrameCodec();timing=Timing(period=.1)
        tx=Transmitter(codec,frames,timing)
        tx.start(Frame(Kind.ACK,2),0)
        tx.step(0)
        with self.assertRaises(RuntimeError): tx.step(.5)
        self.assertFalse(tx.busy)

if __name__=="__main__":unittest.main()
