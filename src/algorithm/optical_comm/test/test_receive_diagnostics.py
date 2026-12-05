"""Rejected symbol windows retain evidence without relaxing decoding rules."""
import unittest
from optical_comm.codecs import make_codec
from optical_comm.physical.link import Receiver,Timing
from optical_comm.protocol.frame import FrameCodec


class ReceiveDiagnosticsTest(unittest.TestCase):
    def receiver(self):
        rx=Receiver(make_codec('hue_1bit'),FrameCodec(8,8),Timing())
        rx.body_start=1.;rx.index=3
        return rx

    def test_missing_samples_survive_receiver_reset(self):
        rx=self.receiver()
        rx.observe(1.70,'BLUE',1.)
        self.assertIsNone(rx.observe(1.77,'BLUE',1.))
        self.assertEqual(rx.last_error,'unreliable symbol window')
        detail=rx.last_error_detail
        self.assertEqual(detail['symbol_index'],3)
        self.assertEqual(detail['reason'],'insufficient_valid_samples')
        self.assertEqual(detail['samples'],1)
        self.assertEqual(detail['valid_samples'],1)
        self.assertEqual(detail['counts'],{'BLUE':1})
        self.assertEqual(detail['required_samples'],2)
        self.assertIsNone(rx.body_start)
        rx.reset()
        self.assertEqual(rx.last_error_detail,detail)

    def test_color_conflict_and_off_are_visible(self):
        rx=self.receiver()
        for t,s in ((1.65,'BLUE'),(1.69,'GREEN'),(1.73,'UNKNOWN'),(1.77,'OFF')):
            rx.observe(t,s,1.)
        detail=rx.last_error_detail
        self.assertEqual(detail['reason'],'no_symbol_majority')
        self.assertEqual(detail['samples'],3)
        self.assertEqual(detail['valid_samples'],2)
        self.assertEqual(detail['counts'],{'BLUE':1,'GREEN':1,'OFF':1})
        self.assertAlmostEqual(detail['max_sample_gap_ms'],40.)

    def test_low_confidence_is_separate_from_color_count(self):
        rx=self.receiver()
        for t,c in ((1.65,1.),(1.69,.1),(1.73,.1),(1.77,1.)):
            rx.observe(t,'GREEN',c)
        self.assertEqual(rx.last_error_detail['counts'],{'GREEN':3})
        self.assertEqual(rx.last_error_detail['valid_samples'],1)
        self.assertEqual(rx.last_error_detail['reason'],'insufficient_valid_samples')


if __name__=='__main__':unittest.main()
