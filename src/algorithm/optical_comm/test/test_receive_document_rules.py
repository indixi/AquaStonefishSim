"""Receiver regressions including the project's UNKNOWN-as-OFF rule."""
import unittest
from optical_comm.codecs import make_codec
from optical_comm.protocol.frame import Frame,FrameCodec,Kind
from optical_comm.physical.link import Timing,Transmitter,Receiver

class DocumentReceiverTest(unittest.TestCase):
    def recover(self,ambient=False,unknown_data=False,unknown_off=False):
        codec=make_codec("hue_1bit");frames=FrameCodec();timing=Timing()
        tx=Transmitter(codec,frames,timing);rx=Receiver(codec,frames,timing)
        target=Frame(Kind.ACK,2);tx.start(target,0);received=[]
        for i in range(500):
            t=i*.01;symbol,_=tx.step(t)
            if ambient and symbol=="OFF":symbol="GREEN"
            confidence=1.
            if unknown_off and symbol=="OFF":symbol="UNKNOWN";confidence=0.
            if unknown_data and t>=1.0 and i%2==0:symbol="UNKNOWN";confidence=0.
            frame=rx.observe(t+500,symbol,confidence)
            if frame is not None:received.append(frame)
        return target,received,rx
    def test_non_sync_background_can_fill_preamble_off_slots(self):
        target,received,rx=self.recover(ambient=True)
        self.assertEqual(received,[target])
        self.assertGreater(rx.sync_candidates_seen,0)
        self.assertEqual(rx.frames_received,1)
    def test_unknown_off_slots_anchor_and_recover_the_frame(self):
        target,received,_=self.recover(unknown_off=True)
        self.assertEqual(received,[target])
    def test_unknown_data_images_count_as_off_against_data_votes(self):
        _,received,rx=self.recover(unknown_data=True)
        self.assertEqual(received,[])
        self.assertGreater(rx.errors,0)
    def test_off_is_not_a_valid_data_vote_and_constant_blue_is_not_sync(self):
        codec=make_codec("hue_1bit");rx=Receiver(codec,FrameCodec(),Timing())
        rx.history.extend([(0,"BLUE",1),(1,"BLUE",1),(2,"OFF",1),(3,"OFF",1),(4,"OFF",1)])
        self.assertIsNone(rx._vote(0,4,codec.data_symbols))
        rx.reset()
        for i in range(300):self.assertIsNone(rx.observe(i*.01,"BLUE",1))
        self.assertIsNone(rx.body_start)

if __name__=="__main__":unittest.main()
