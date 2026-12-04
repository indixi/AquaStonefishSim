import unittest
from optical_comm.protocol.frame import Frame, Kind
from optical_comm.protocol.state_machine import Protocol, ProtocolConfig


class ProtocolTest(unittest.TestCase):
    def setUp(self):
        self.cfg = ProtocolConfig(ack_timeout=1, read_timeout=4, app_timeout=2, max_retries=1)
        self.l = Protocol("leader", 1, config=self.cfg, peers=(2, 3))
        self.f = Protocol("follower", 2, config=self.cfg)
        self.other = Protocol("follower", 3, config=self.cfg)

    def deliver(self, sender, receivers, now=0):
        frames = sender.drain_tx()
        for frame in frames:
            sender.tx_done(frame, now)
            for receiver in receivers:
                receiver.receive(frame, now)
        return frames

    def kinds(self, node):
        return [e.kind for e in node.drain_events()]

    def test_write_is_acknowledged_and_only_addressee_answers(self):
        self.l.submit("WRITE", 2, "10110010", "w", 0)
        self.assertEqual(self.deliver(self.l, [self.f, self.other]), [Frame(Kind.WRITE, 2, "10110010")])
        self.assertEqual(self.other.drain_tx(), [])
        self.assertEqual([e.bits for e in self.f.drain_events() if e.kind == "DATA_RECEIVED"], ["10110010"])
        self.assertEqual(self.deliver(self.f, [self.l, self.other]), [Frame(Kind.ACK, 2)])
        events = self.l.drain_events()
        self.assertEqual([(e.kind, e.request_id, e.peer_id) for e in events], [("WRITE_CONFIRMED", "w", 2)])
        self.assertEqual(self.l.state, "IDLE")

    def test_read_asks_upper_layer_then_replies(self):
        self.l.submit("READ", 3, "", "r", 0)
        self.deliver(self.l, [self.f, self.other])
        self.assertEqual(self.f.drain_events(), [])
        token = next(e.request_id for e in self.other.drain_events() if e.kind == "DATA_REQUEST")
        self.assertEqual(self.other.state, "WAIT_APPLICATION")
        self.other.provide_bits(token, "0011001100", .1)
        self.assertEqual(self.deliver(self.other, [self.l, self.f], .2), [Frame(Kind.REPLY, 3, "0011001100")])
        events = self.l.drain_events()
        self.assertEqual([(e.kind, e.bits) for e in events], [("READ_COMPLETED", "0011001100")])

    def test_lost_ack_retries_once_then_fails(self):
        self.l.submit("WRITE", 2, "1", "w", 0)
        first = self.deliver(self.l, [self.f], 0)
        self.f.drain_tx()  # ACK lost
        self.l.tick(1.1)
        self.assertIn("RETRY", self.kinds(self.l))
        self.assertEqual(self.deliver(self.l, [self.f], 1.1), first)
        self.f.drain_tx()  # lost again
        self.l.tick(2.2)
        events = self.l.drain_events()
        self.assertEqual([(e.kind, e.request_id) for e in events], [("FAILED", "w")])
        self.assertIsNone(self.l.pending)

    def test_timeout_starts_only_after_frame_was_shown(self):
        self.l.submit("WRITE", 2, "1", "w", 0)
        frame = self.l.pop_tx()
        self.l.tick(100)
        self.assertEqual(self.kinds(self.l), [])
        self.l.tx_done(frame, 100)
        self.l.tick(100.5)
        self.assertEqual(self.kinds(self.l), [])
        self.l.tick(101.1)
        self.assertEqual(self.kinds(self.l), ["RETRY"])

    def test_answer_from_wrong_peer_or_wrong_type_is_ignored(self):
        self.l.submit("WRITE", 2, "1", "w", 0)
        self.deliver(self.l, [])
        self.l.receive(Frame(Kind.ACK, 3), .1)
        self.l.receive(Frame(Kind.REPLY, 2, "1"), .1)
        self.assertIsNotNone(self.l.pending)
        self.l.receive(Frame(Kind.ACK, 2), .2)
        self.assertEqual(self.kinds(self.l), ["WRITE_CONFIRMED"])

    def test_read_retry_while_upper_layer_busy_does_not_ask_twice(self):
        self.l.submit("READ", 2, "", "r", 0)
        request = self.deliver(self.l, [self.f])[0]
        self.f.receive(request, .5)
        self.assertEqual(self.kinds(self.f), ["DATA_REQUEST"])

    def test_upper_layer_timeout_drops_request(self):
        self.l.submit("READ", 2, "", "r", 0)
        self.deliver(self.l, [self.f])
        token = next(e.request_id for e in self.f.drain_events())
        self.f.tick(2.1)
        self.assertEqual(self.kinds(self.f), ["FAILED"])
        with self.assertRaises(ValueError):
            self.f.provide_bits(token, "1", 2.2)

    def test_invalid_commands_are_rejected(self):
        for args in (("WRITE", 2, ""), ("WRITE", 2, "1" * 16), ("READ", 2, "1"),
                     ("WRITE", 1, "1"), ("WRITE", 4, "1"), ("OPEN", 2, "")):
            with self.subTest(args=args):
                with self.assertRaises(ValueError):
                    self.l.submit(*args)
        with self.assertRaises(ValueError):
            self.f.submit("WRITE", 1, "1")
        self.l.submit("WRITE", 2, "1")
        with self.assertRaises(ValueError):
            self.l.submit("READ", 3, "")

    def test_abort_reports_pending_operation(self):
        self.l.submit("WRITE", 2, "1", "w", 0)
        self.l.abort("engine disconnected")
        self.assertEqual(self.l.drain_tx(), [])
        self.assertIsNone(self.l.pending)
        self.assertEqual([(e.kind, e.request_id) for e in self.l.drain_events()], [("FAILED", "w")])

    def test_failed_local_transmission_retries(self):
        self.l.submit("WRITE", 2, "1", "w", 0)
        frame = self.l.pop_tx()
        self.l.tx_failed(frame, 1, "missed deadline")
        self.l.tick(1)
        self.assertEqual(self.l.pop_tx(), frame)


if __name__ == "__main__":
    unittest.main()
