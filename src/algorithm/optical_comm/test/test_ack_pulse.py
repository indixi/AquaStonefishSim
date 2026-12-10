"""A context-bound OFF/GREEN/OFF pulse confirms WRITE, never reports results."""
import unittest

from optical_comm.codecs import make_codec
from optical_comm.physical.link import Receiver, Timing, Transmitter
from optical_comm.protocol.frame import Frame, FrameCodec, Kind
from optical_comm.runtime_config import frame_durations, derive_protocol_config


class AckPulseTest(unittest.TestCase):
    def setUp(self):
        self.codec = make_codec('hue_1bit')
        self.frames = FrameCodec(8, 8)
        self.timing = Timing(period=.3)

    def receiver(self, peer=2):
        rx = Receiver(self.codec, self.frames, self.timing, ack_pulse=True)
        rx.set_ack_context(peer)
        return rx

    def feed(self, rx, waveform, hz=30, phase=0., start=0., seconds=1.5):
        found = []
        for tick in range(int(seconds * hz)):
            t = tick / hz + phase
            result = rx.observe(start + t, waveform(t))
            if result is not None:
                found.append(result)
        return found

    @staticmethod
    def pulse(t):
        return 'GREEN' if .3 <= t < .6 else 'OFF'

    def test_wire_has_only_three_slots_and_no_encoded_fields(self):
        tx = Transmitter(self.codec, self.frames, self.timing, ack_pulse=True)
        events = []
        tx.trace = lambda kind, **data: events.append((kind, data))
        target = Frame(Kind.ACK, 2)
        self.assertAlmostEqual(tx.duration(target), .9)
        tx.start(target, 0.)
        self.assertEqual(events[0][1]['symbols'], ['OFF', 'GREEN', 'OFF'])
        self.assertEqual(events[0][1]['bits'], '')
        normal = Transmitter(self.codec, self.frames, self.timing)
        for kind, bits in ((Kind.WRITE, '101'), (Kind.READ, ''), (Kind.REPLY, '101')):
            frame = Frame(kind, 2, bits)
            self.assertEqual(tx.duration(frame), normal.duration(frame))

    def test_camera_phases_and_peers_deliver_once_only_after_off_tail(self):
        for peer in (2, 3):
            for hz in (19, 25, 30):
                for phase in (0., .007, .021):
                    with self.subTest(peer=peer, hz=hz, phase=phase):
                        rx = self.receiver(peer)
                        self.assertEqual(self.feed(rx, self.pulse, hz, phase), [Frame(Kind.ACK, peer)])
                        self.assertEqual(rx.ack_sync_status['last_method'], 'green_off_pulse')
        rx = self.receiver()
        self.assertEqual(self.feed(rx, self.pulse, seconds=.7), [])

    def test_constant_color_short_flash_missing_tail_and_missing_guard_rejected(self):
        for waveform in (
                lambda t: 'GREEN', lambda t: 'BLUE', lambda t: 'OFF',
                lambda t: 'GREEN' if .3 <= t < .33 else 'OFF',
                lambda t: 'OFF' if t < .3 else 'GREEN',
                lambda t: 'GREEN' if t < .3 else 'OFF',
                lambda t: 'GREEN' if .3 <= t < 1.0 else 'OFF'):
            self.assertEqual(self.feed(self.receiver(), waveform), [])

    def test_unknown_remains_off_but_low_confidence_green_is_not_ack(self):
        rx = self.receiver()
        self.assertEqual(self.feed(rx, lambda t: 'UNKNOWN' if self.pulse(t) == 'OFF' else 'GREEN'),
                         [Frame(Kind.ACK, 2)])
        rx = self.receiver()
        for tick in range(45):
            self.assertIsNone(rx.observe(tick / 30., self.pulse(tick / 30.), .1))

    def test_gap_context_change_and_cancel_discard_partial_sequence(self):
        for change in ('gap', 'peer', 'cancel'):
            rx = self.receiver()
            self.feed(rx, self.pulse, seconds=.6)
            if change != 'gap':rx.set_ack_context(3 if change == 'peer' else None)
            start = 2. if change == 'gap' else .6
            self.assertEqual(self.feed(rx, lambda t: 'OFF', start=start), [])
            rx.set_ack_context(2)
            self.assertEqual(self.feed(rx, self.pulse, start=4.), [Frame(Kind.ACK, 2)])

    def test_no_ack_outside_wait_and_next_wait_can_confirm_again(self):
        rx = self.receiver(None)
        self.assertEqual(self.feed(rx, self.pulse), [])
        for start in (2., 4.):
            rx.set_ack_context(2)
            self.assertEqual(self.feed(rx, self.pulse, start=start), [Frame(Kind.ACK, 2)])
            rx.set_ack_context(None)

    def test_timeout_budget_uses_pulse_duration(self):
        ack, _ = frame_durations(self.codec, self.frames, self.timing, ack_pulse=True)
        self.assertAlmostEqual(ack, .9)
        cfg = derive_protocol_config(self.codec, self.frames, self.timing, .9,
                                     {}, ack_after_accept=True, ack_pulse=True)
        self.assertAlmostEqual(cfg.ack_timeout, .9 + .9 + 1. + cfg.app_timeout)

    def test_bridge_opens_only_after_write_tx_and_resets_on_retry_abort_and_read(self):
        import ast
        from pathlib import Path
        from types import SimpleNamespace
        from optical_comm.protocol.state_machine import Protocol, ProtocolConfig
        from optical_comm.protocol.frame import ResultCodec
        tree = ast.parse((Path(__file__).resolve().parents[1] / 'src/optical_comm/ros_bridge.py').read_text(encoding='utf-8'))
        cls = next(n for n in tree.body if isinstance(n, ast.ClassDef))
        method = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == '_sync_ack_context')
        env = {}
        exec(compile(ast.Module(body=[method], type_ignores=[]), '<context>', 'exec'), env)
        node = SimpleNamespace(protocol=Protocol('leader', 1, config=ProtocolConfig(ack_timeout=3.), max_payload_bits=255),
                               rx=self.receiver(None), ack_pulse=True, ack_without_preamble=False,
                               result_frames=ResultCodec(10, 10))
        sync = lambda: env['_sync_ack_context'](node)
        node.protocol.submit('WRITE', 2, '1', 'task', 0.)
        outgoing = node.protocol.pop_tx(); sync()
        self.assertIsNone(node.rx.ack_sync_status['peer'])
        node.protocol.tx_done(outgoing, 1.); sync()
        self.assertEqual(node.rx.ack_sync_status['peer'], 2)
        self.feed(node.rx, self.pulse, start=1., seconds=.6)
        node.protocol.tick(5.); sync()
        self.assertIsNone(node.rx.ack_sync_status['peer'])
        node.protocol.tx_done(node.protocol.pop_tx(), 6.); sync()
        self.assertEqual(node.rx.ack_sync_status['pulse_stage'], 'guard')
        ack = self.feed(node.rx, self.pulse, start=6.)
        self.assertEqual(ack, [Frame(Kind.ACK, 2)])
        node.protocol.receive(ack[0], 7.); sync()
        self.assertIsNone(node.rx.ack_sync_status['peer'])
        self.assertIn('WRITE_CONFIRMED', [e.kind for e in node.protocol.drain_events()])
        node.protocol.submit('READ', 2, '', 'result', 8.)
        node.protocol.tx_done(node.protocol.pop_tx(), 9.); sync()
        self.assertIsNone(node.rx.ack_sync_status['peer'])
        self.assertEqual(node.rx.phase, 'WAIT_RESULT_EDGE')
        node.protocol.abort('restart'); sync()
        self.assertEqual(node.rx.phase, 'SEARCHING_SYNC')

    def test_follower_only_queues_ack_after_application_acceptance(self):
        from optical_comm.protocol.state_machine import Protocol
        follower = Protocol('follower', 2, max_payload_bits=255, ack_after_accept=True)
        follower.receive(self.frames.decode(self.frames.encode(Frame(Kind.WRITE, 2, '101'))), 0.)
        self.assertIsNone(follower.pop_tx())
        event = next(e for e in follower.drain_events() if e.kind == 'DATA_RECEIVED')
        follower.accept_write(event.request_id, .1)
        ack = follower.pop_tx()
        self.assertEqual(ack, Frame(Kind.ACK, 2))
        self.assertAlmostEqual(Transmitter(self.codec, self.frames, self.timing, ack_pulse=True).duration(ack), .9)

    def test_ack_visible_to_other_armed_follower_does_not_start_motion(self):
        from multi_cooperate.scenario_helpers.signals import ScenarioSignals
        for hz in (19, 25, 30):
            for phase in (0., .007, .021):
                node = ScenarioSignals(3)
                node.update(1, 'armed', True, 0.)
                for tick in range(2 * hz):
                    now = tick / hz + phase
                    node.observe({'GREEN'} if self.pulse(now) == 'GREEN' else set(), now)
                self.assertEqual(node.drain_events(), [], 'another follower ACK must not cause START')
                for tick in range(2 * hz):
                    t = tick / hz + phase
                    node.observe({'GREEN'} if .3 <= t < .75 else set(), 3. + t)
                self.assertEqual(node.drain_events(), ['START'])


if __name__ == '__main__':
    unittest.main()
