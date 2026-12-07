import unittest
import numpy as np
from optical_comm.codecs.base import Hue1BitCodec
from optical_comm.physical.link import Transmitter, Receiver, Timing
from optical_comm.protocol.frame import Frame, FrameCodec, Kind
from optical_comm.vision.hue import HueClassifier


class TraceTests(unittest.TestCase):
    def test_trace_records_wire_plan_windows_and_frame_without_changing_decode(self):
        codec, frames, timing = Hue1BitCodec(), FrameCodec(8, 8), Timing()
        tx, rx = Transmitter(codec, frames, timing), Receiver(codec, frames, timing)
        events = []
        tx.trace = rx.trace = lambda kind, **data: events.append(dict(kind=kind, **data))
        target = Frame(Kind.WRITE, 2, '101010101010101010101010')
        tx.start(target, 0.)
        received = []
        for i in range(540):
            now = i * .02
            symbol, _ = tx.step(now)
            frame = rx.observe(now, symbol)
            if frame: received.append(frame)
        self.assertEqual(received, [target])
        plans = [e for e in events if e['kind'] == 'tx_plan']
        self.assertEqual(len(plans), 1)
        self.assertEqual(len(plans[0]['bits']), 44)
        windows = [e for e in events if e['kind'] == 'rx_window']
        self.assertEqual(len(windows), 44)
        self.assertIn('samples', windows[0])
        self.assertEqual(windows[0]['symbol_index'], 0)
        self.assertTrue(any(e['kind'] == 'rx_frame' for e in events))

    def test_failed_window_preserves_off_evidence_and_index_before_reset(self):
        rx = Receiver(Hue1BitCodec(), FrameCodec(8, 8), Timing())
        events = []
        rx.trace = lambda kind, **data: events.append(dict(kind=kind, **data))
        rx.body_start = 0.
        for t in (.05, .08, .11, .14, .17): rx.observe(t, 'UNKNOWN', 0.)
        errors = [e for e in events if e['kind'] == 'rx_error']
        self.assertEqual(len(errors), 1)
        self.assertEqual(errors[0]['symbol_index'], 0)
        windows = [e for e in events if e['kind'] == 'rx_window']
        self.assertEqual(windows[0]['picked'], None)
        self.assertEqual(windows[0]['samples'][0][1], 'OFF')

    def test_classifier_explains_filtering_without_changing_output(self):
        h = HueClassifier(background_frames=1, min_pixels=4, centers={'BLUE':240., 'GREEN':120.})
        blank = np.zeros((10, 10, 3), dtype=np.uint8)
        h.classify(blank)
        self.assertEqual(h.classify(blank).symbol, 'OFF')
        self.assertEqual(h.diagnostics['reason'], 'no_candidates')
        image = blank.copy(); image[0, :2] = (255, 0, 0)
        self.assertEqual(h.classify(image).symbol, 'OFF')
        self.assertEqual(h.diagnostics['reason'], 'too_few_pixels')
        image[1, :4] = (0, 255, 0)
        self.assertEqual(h.classify(image).symbol, 'UNKNOWN')
        self.assertEqual(h.diagnostics['reason'], 'ambiguous_colors')


if __name__ == '__main__': unittest.main()
