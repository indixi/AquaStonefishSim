"""Optional ACK recovery uses observed guard/header edges, not app delays."""
from bisect import bisect_right
import math
import unittest

import numpy as np

from optical_comm.codecs import make_codec
from optical_comm.physical.link import Receiver, Timing, Transmitter
from optical_comm.protocol.frame import Frame, FrameCodec, Kind
from optical_comm.runtime_config import derive_protocol_config, frame_durations
from optical_comm.vision import HueClassifier


class AckWithoutPreambleTest(unittest.TestCase):
    def setUp(self):
        self.codec = make_codec('hue_1bit')
        self.frames = FrameCodec(8, 8)
        self.timing = Timing()

    def receiver(self, peer=2):
        receiver = Receiver(self.codec, self.frames, self.timing)
        receiver.set_ack_context(peer)
        return receiver

    def stream(self, receiver, target, start=0., phase=0., mutate=None,
               preamble_free=True, images=False, repeat_context=False):
        tx = Transmitter(self.codec, self.frames, self.timing,
                         ack_without_preamble=preamble_free)
        tx.start(target, start)
        # The LED holds each 50 Hz scheduler output until the next callback;
        # the independent 30 Hz camera does not advance the transmitter.
        ticks = range(math.floor((start - .3) * 50),
                      math.ceil((start + tx.duration(target) + 1.) * 50))
        scheduler_times = [tick / 50. for tick in ticks]
        scheduler_states = [tx.step(now)[0] for now in scheduler_times]
        detector = HueClassifier(background_frames=1, min_pixels=8)
        detector.classify(np.zeros((16, 16, 3), dtype=np.uint8))
        recovered = []
        for tick in range(int((tx.duration(target) + .8) * 30)):
            now = start - .2 + phase + tick / 30.
            symbol = scheduler_states[bisect_right(scheduler_times, now) - 1]
            if mutate is not None:
                symbol = mutate(now - start, symbol)
            confidence = 1.
            if images:
                sample = np.zeros((16, 16, 3), dtype=np.uint8)
                if symbol != 'OFF':
                    sample[3:7, 3:7] = (255, 0, 0) if symbol == 'BLUE' else (0, 255, 0)
                observation = detector.classify(sample)
                symbol, confidence = observation.symbol, observation.confidence
            if repeat_context:
                receiver.set_ack_context(2)
            frame = receiver.observe(now + 1234., symbol, confidence)
            if frame is not None:
                recovered.append(frame)
        return recovered

    def test_only_ack_omits_preamble_and_retains_twenty_data_bits(self):
        tx = Transmitter(self.codec, self.frames, self.timing, ack_without_preamble=True)
        target = Frame(Kind.ACK, 2)
        self.assertAlmostEqual(tx.duration(target), 4.4)
        tx.start(target, 0.)
        states = []
        for tick in range(220):
            symbol, _ = tx.step(tick * .02)
            if tick % 10 == 5:
                states.append(symbol)
        self.assertEqual(states[0], 'OFF')
        self.assertEqual(states[1:3], ['GREEN', 'GREEN'])
        self.assertEqual(states[-1], 'OFF')
        self.assertEqual(self.frames.decode(self.codec.decode(states[1:-1])), target)
        legacy = Transmitter(self.codec, self.frames, self.timing)
        self.assertAlmostEqual(legacy.duration(target), 5.2)
        for frame in (Frame(Kind.WRITE, 2, '101'), Frame(Kind.READ, 2), Frame(Kind.REPLY, 2, '101')):
            self.assertEqual(tx.duration(frame), legacy.duration(frame))

    def test_camera_phase_sweep_and_unrelated_clock_recover_ack(self):
        target = Frame(Kind.ACK, 2)
        for delay in (0., .137, 7.493):
            for phase_index in range(12):
                with self.subTest(delay=delay, phase=phase_index):
                    rx = self.receiver()
                    self.assertEqual(self.stream(rx, target, start=delay,
                        phase=phase_index / 360., images=True, repeat_context=True), [target])
                    self.assertEqual(rx.sync_candidates_seen, 0)

    def test_corrupt_crc_rejects_then_context_recovers_next_ack(self):
        rx = self.receiver()
        target = Frame(Kind.ACK, 2)
        def corrupt(now, symbol):
            return ('GREEN' if symbol == 'BLUE' else 'BLUE') if 4.0 <= now < 4.2 else symbol
        self.assertEqual(self.stream(rx, target, mutate=corrupt), [])
        self.assertIn('CRC', rx.last_error)
        self.assertEqual(self.stream(rx, target, start=10.), [target])

    def test_wrong_peer_rejected_then_expected_peer_recovers(self):
        rx = self.receiver()
        self.assertEqual(self.stream(rx, Frame(Kind.ACK, 1)), [])
        self.assertGreater(rx.errors,0)  # later header recovery attempts may replace the last diagnostic
        self.assertEqual(self.stream(rx, Frame(Kind.ACK, 2), start=10.), [Frame(Kind.ACK, 2)])

    def test_unreliable_ack_window_retains_diagnostics_and_recovers(self):
        rx = self.receiver()
        target = Frame(Kind.ACK, 2)
        self.assertEqual(self.stream(rx, target,
            mutate=lambda now, symbol: 'OFF' if .8 <= now < 1.0 else symbol), [])
        self.assertEqual(rx.last_error, 'unreliable symbol window')
        self.assertEqual(rx.last_error_detail['reason'], 'insufficient_valid_samples')
        self.assertIn('OFF', rx.last_error_detail['counts'])
        self.assertEqual(self.stream(rx, target, start=10.), [target])

    def test_multiple_off_guard_slots_recover_at_all_camera_phases(self):
        target = Frame(Kind.ACK, 2)
        for guards in (2, 3):
            self.timing = Timing(guard_symbols=guards)
            for phase_index in range(12):
                with self.subTest(guards=guards, phase=phase_index):
                    self.assertEqual(self.stream(self.receiver(), target,
                        phase=phase_index / 360.), [target])

    def test_green_idle_does_not_hide_complete_ack_header(self):
        for peer in (2,3):
            for phase in (0.,.009,.021):
                with self.subTest(peer=peer,phase=phase):
                    rx=self.receiver(peer);target=Frame(Kind.ACK,peer)
                    self.assertEqual(self.stream(rx,target,phase=phase,
                        mutate=lambda now,symbol:'GREEN' if symbol=='OFF' else symbol),[target])
                    self.assertEqual(rx.ack_sync_status['last_method'],'header_transition')

    def test_non_off_idle_still_requires_a_complete_valid_ack(self):
        for idle in ('BLUE','GREEN'):
            rx=self.receiver();target=Frame(Kind.ACK,2)
            self.assertEqual(self.stream(rx,target,mutate=lambda now,s:idle if s=='OFF' else s),[target])
            rx=self.receiver()
            self.assertEqual(self.stream(rx,target,mutate=lambda now,s:idle),[])

    def test_green_idle_does_not_bypass_crc_or_peer_validation(self):
        for expected in (2,3):
            for sender in (0,1,2,3):
                if sender==expected:continue
                for phase in (0.,.017):
                    with self.subTest(expected=expected,sender=sender,phase=phase):
                        rx=self.receiver(expected)
                        self.assertEqual(self.stream(rx,Frame(Kind.ACK,sender),phase=phase,
                            mutate=lambda now,s:'GREEN' if s=='OFF' else s),[])
        rx=self.receiver(2)
        def corrupt(now,s):
            if 4.0<=now<4.2:return 'GREEN' if s=='BLUE' else 'BLUE'
            return 'GREEN' if s=='OFF' else s
        self.assertEqual(self.stream(rx,Frame(Kind.ACK,2),mutate=corrupt),[])
        self.assertGreater(rx.errors,0)

    def test_ack_edge_diagnostics_distinguish_silent_search_from_decode(self):
        rx=self.receiver()
        for i in range(30):rx.observe(i/30.,'GREEN')
        self.assertEqual(rx.ack_sync_status['peer'],2)
        self.assertEqual(rx.ack_sync_status['off_edges'],0)
        self.assertEqual(rx.ack_sync_status['header_edges'],0)
        rx.observe(1.,'BLUE')
        self.assertEqual(rx.ack_sync_status['header_edges'],1)
        rx.set_ack_context(None)
        self.assertEqual(rx.phase,'SEARCHING_SYNC')
        self.assertIsNone(rx.ack_sync_status['peer'])

    def test_single_off_sample_and_stale_off_edge_do_not_qualify(self):
        for observations in (((0., 'OFF'), (.01, 'GREEN')),
                             ((0., 'OFF'), (.04, 'OFF'), (.08, 'OFF'), (10., 'GREEN'))):
            rx = self.receiver()
            for now, symbol in observations:
                rx.observe(now, symbol)
            self.assertIsNone(rx.body_start)

    def test_normal_traffic_is_suppressed_until_context_cleared(self):
        for frame in (Frame(Kind.WRITE, 2, '101'), Frame(Kind.READ, 2), Frame(Kind.REPLY, 2, '101')):
            rx = self.receiver()
            self.assertEqual(self.stream(rx, frame), [])
            self.assertEqual(rx.sync_candidates_seen, 0)
            rx.set_ack_context(None)
            self.assertEqual(self.stream(rx, frame, start=10.), [frame])

    def test_change_or_clear_context_discards_partial_ack(self):
        for next_peer in (1, None):
            rx = self.receiver()
            for tick in range(20):
                rx.observe(tick * .02, 'OFF' if tick < 10 else 'GREEN')
            self.assertIsNotNone(rx.body_start)
            rx.set_ack_context(next_peer)
            self.assertIsNone(rx.body_start)
            self.assertEqual(rx.bits, '')

    def test_non_ack_header_is_rejected_before_long_body_can_block_ack(self):
        rx = self.receiver()
        # OFF guard followed by REPLY's 10 header, without any trailing body.
        for tick in range(30):
            now = tick * .02
            symbol = 'OFF' if now < .2 else ('GREEN' if now < .4 else 'BLUE')
            rx.observe(now, symbol)
        self.assertEqual(rx.errors, 1)
        self.assertIn('expected ACK', rx.last_error)
        self.assertIsNone(rx.body_start)
        self.assertEqual(self.stream(rx, Frame(Kind.ACK, 2), start=10.), [Frame(Kind.ACK, 2)])

    def test_long_application_wait_does_not_expire_physical_context(self):
        rx = self.receiver()
        for tick in range(270):
            rx.set_ack_context(2)
            rx.observe(1234. + tick / 30., 'OFF')
        self.assertEqual(self.stream(rx, Frame(Kind.ACK, 2), start=10.137), [Frame(Kind.ACK, 2)])

    def test_cancel_context_mid_ack_prevents_delivery_and_resumes_normal_frames(self):
        rx = self.receiver()
        def cancel(now, symbol):
            if now >= 1.:
                rx.set_ack_context(None)
            return symbol
        self.assertEqual(self.stream(rx, Frame(Kind.ACK, 2), mutate=cancel), [])
        target = Frame(Kind.WRITE, 2, '101')
        self.assertEqual(self.stream(rx, target, start=10.), [target])

    def test_incompatible_modulations_and_invalid_peers_fail_explicitly(self):
        for name in ('hue_2bit', 'blue_level_1bit', 'blue_green_2bit'):
            codec = make_codec(name)
            with self.assertRaisesRegex(ValueError, 'hue_1bit'):
                Transmitter(codec, self.frames, self.timing, ack_without_preamble=True)
            rx = Receiver(codec, self.frames, self.timing)
            with self.assertRaisesRegex(ValueError, 'hue_1bit'):
                rx.set_ack_context(2)
        for peer in (-1, 4, True, '2'):
            with self.assertRaises(ValueError):
                self.receiver(peer)

    def test_duration_and_timeout_opt_in_keeps_legacy_default(self):
        for frames, expected_ack in ((self.frames, 4.4), (FrameCodec(), 2.8)):
            args = (self.codec, frames, self.timing)
            ack, longest = frame_durations(*args, ack_without_preamble=True)
            old_ack, old_longest = frame_durations(*args)
            self.assertAlmostEqual(ack, expected_ack)
            self.assertAlmostEqual(old_ack - ack, .8)
            self.assertEqual(longest, old_longest)
            settings = dict(ack_timeout=0, read_timeout=0, app_timeout=2.)
            config = derive_protocol_config(*args, .6, settings,
                ack_after_accept=True, ack_without_preamble=True)
            self.assertAlmostEqual(config.ack_timeout, .6 + 2. + expected_ack + 1.)


if __name__ == '__main__':
    unittest.main()
