"""A final ACK sender must see the complete START after its TX guard finishes."""
import unittest

from multi_cooperate.scenario_helpers.signals import ScenarioSignals
from optical_comm.auxiliary import AuxiliaryLights
from optical_comm.codecs import make_codec
from optical_comm.physical.link import Receiver, Timing, Transmitter
from optical_comm.protocol.frame import Frame, FrameCodec, Kind


class AckStartBoundaryTest(unittest.TestCase):
    def exchange(self, camera_hz, camera_phase, guarded=True, pulse=False):
        codec, frames, timing = make_codec('hue_1bit'), FrameCodec(8, 8), Timing()
        if pulse:timing = Timing(period=.3)
        follower_tx = Transmitter(codec, frames, timing, ack_without_preamble=True, ack_pulse=pulse)
        leader_rx = Receiver(codec, frames, timing, ack_pulse=pulse)
        leader_rx.set_ack_context(2)
        leader_signals, follower_signals = ScenarioSignals(1), ScenarioSignals(2)
        leader_signals.update(1, 'armed', True, 0.)
        follower_signals.update(1, 'armed', True, 0.)
        leader_lamp = AuxiliaryLights()
        target = Frame(Kind.ACK, 2)
        follower_tx.start(target, 0.)
        # Independent 50 Hz LED, 10 Hz application and camera callbacks. LED
        # colors are held between scheduler callbacks, including ACK OFF tail.
        events = [(tick / 50., 'led') for tick in range(400)]
        events += [(tick / 10., 'pipeline') for tick in range(80)]
        events += [(tick / camera_hz, 'leader_camera') for tick in range(8 * camera_hz)]
        events += [((tick + camera_phase) / camera_hz, 'follower_camera')
                   for tick in range(8 * camera_hz)]
        order = dict(led=0, pipeline=1, leader_camera=2, follower_camera=3)
        events.sort(key=lambda event: (event[0], order[event[1]]))
        ack_at = ack_finished = first_green = None
        follower_symbol = leader_symbol = 'OFF'
        received, starts = [], []
        for now, event in events:
            if event == 'led':
                follower_symbol, finished = follower_tx.step(now)
                if finished is not None:
                    ack_finished = now
                leader_symbol = leader_lamp.symbol(now)
                if leader_symbol == 'GREEN' and first_green is None:
                    first_green = now
            elif event == 'pipeline' and ack_at is not None:
                leader_signals.begin_start(now)
                # Matches the bridge's received-frame turnaround boundary.
                leader_lamp.accept(leader_signals.command(now), now,
                                   not_before=ack_at + .6 if guarded else None)
            elif event == 'leader_camera' and ack_at is None:
                frame = leader_rx.observe(now, follower_symbol)
                if frame is not None:
                    received.append(frame)
                    ack_at = now
            elif event == 'follower_camera' and not follower_tx.busy:
                follower_signals.observe({'GREEN'} if leader_symbol == 'GREEN' else set(), now)
                starts.extend(follower_signals.drain_events())
        return target, received, starts, ack_at, ack_finished, first_green

    def test_start_guard_preserves_off_edge_for_final_ack_sender(self):
        for camera_hz in (19, 25, 30):
            for camera_phase in (0., .25, .5, .75):
                with self.subTest(camera_hz=camera_hz, camera_phase=camera_phase):
                    target, received, starts, ack_at, ack_finished, first_green = self.exchange(
                        camera_hz, camera_phase)
                    self.assertEqual(received, [target])
                    self.assertLess(ack_at, ack_finished)
                    self.assertEqual(starts, ['START'])
                    self.assertGreaterEqual(first_green, ack_at + .6 + .3 - 1e-9)

    def test_unprotected_boundary_reproduces_missed_start(self):
        target, received, starts, ack_at, ack_finished, first_green = self.exchange(30, .75, guarded=False)
        self.assertEqual(received, [target])
        self.assertLess(ack_at, ack_finished)
        self.assertLess(first_green, ack_at + .6 + .3)
        self.assertEqual(starts, [])

    def test_pulse_ack_preserves_real_scheduler_and_start_boundary(self):
        for hz in (19, 25, 30):
            for phase in (0., .25, .5, .75):
                target, received, starts, ack_at, ack_finished, first_green = self.exchange(hz, phase, pulse=True)
                self.assertEqual(received, [target])
                self.assertEqual(starts, ['START'])
                self.assertLess(ack_at, ack_finished)


if __name__ == '__main__':
    unittest.main()
