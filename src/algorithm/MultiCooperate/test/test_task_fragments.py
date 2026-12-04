import binascii
import unittest

from multi_cooperate.task_encoding.fragments import Assembler, pack


def frames_for_envelope(raw, transfer_id=0):
    header = format(transfer_id, "02b") + "00000" + format(len(raw), "08b")
    return [header] + [format(transfer_id, "02b") + format(i, "05b") + format(b, "08b")
                       for i, b in enumerate(raw, 1)]


class FragmentTest(unittest.TestCase):
    def test_header_format_and_crc16_ccitt_false_fixture(self):
        # Two-byte bit length + padded body + CRC16 of those bytes.
        body = bytes.fromhex("0003a0")
        expected = frames_for_envelope(body + binascii.crc_hqx(body, 0xffff).to_bytes(2, "big"), 2)
        self.assertEqual(pack("101", 2), expected)
        self.assertEqual(expected[0], "100000000000101")

    def test_every_length_up_to_capacity_roundtrips_and_delivers_once(self):
        for length in (0, 1, 7, 8, 9, 215, 216):
            bits = ("10110010" * 27)[:length]
            receiver = Assembler()
            frames = pack(bits, 3)
            self.assertTrue(all(len(frame) == 15 for frame in frames))
            output = [receiver.receive(frame) for frame in frames]
            self.assertEqual(output, [None] * (len(frames) - 1) + [bits])
            self.assertIsNone(receiver.receive(frames[-1]))

    def test_retry_header_and_data_preserve_partial_progress(self):
        frames = pack("1011010010101", 0)
        receiver = Assembler()
        self.assertIsNone(receiver.receive(frames[0]))
        self.assertIsNone(receiver.receive(frames[1]))
        self.assertIsNone(receiver.receive(frames[0]))
        self.assertIsNone(receiver.receive(frames[1]))
        output = [receiver.receive(frame) for frame in frames[2:]]
        self.assertEqual(output[-1], "1011010010101")
        for frame in frames:
            self.assertIsNone(receiver.receive(frame))

    def test_conflicts_gaps_and_wrong_transfer_are_rejected(self):
        receiver = Assembler(); frames = pack("1" * 16, 1)
        with self.assertRaises(ValueError): receiver.receive(frames[1])
        receiver.receive(frames[0])
        with self.assertRaises(ValueError): receiver.receive(frames[2])
        receiver.receive(frames[1])
        with self.assertRaises(ValueError): receiver.receive(frames[1][:-1] + "1")
        with self.assertRaises(ValueError): receiver.receive("10" + frames[2][2:])
        with self.assertRaises(ValueError): receiver.receive(frames[0][:-1] + ("1" if frames[0][-1] == "0" else "0"))

    def test_new_header_changes_transfer_and_wraps_modulo_four(self):
        receiver = Assembler()
        for transfer_id, bits in ((3, "1"), (0, "01"), (1, "10"), (2, "11"), (3, "00")):
            frames = pack(bits, transfer_id)
            outputs = [receiver.receive(frame) for frame in frames]
            self.assertEqual(outputs[-1], bits)
        receiver.reset()
        with self.assertRaises(ValueError): receiver.receive(frames[1])

    def test_crc_padding_and_declared_bit_length_are_checked(self):
        malformed = [bytes.fromhex("0003a0ffff")]
        # Valid CRC does not excuse nonzero pad bits or extra body bytes.
        for body in (bytes.fromhex("0003a1"), bytes.fromhex("0009a0"), bytes.fromhex("0003a000")):
            malformed.append(body + binascii.crc_hqx(body, 0xffff).to_bytes(2, "big"))
        for raw in malformed:
            receiver = Assembler(); frames = frames_for_envelope(raw)
            for frame in frames[:-1]: receiver.receive(frame)
            with self.subTest(raw=raw.hex()), self.assertRaises(ValueError): receiver.receive(frames[-1])

    def test_invalid_inputs_and_oversized_body_fail_explicitly(self):
        for bits, transfer_id in (("1" * 217, 0), ("2", 0), (None, 0), ("1", 4), ("1", True)):
            with self.assertRaises(ValueError): pack(bits, transfer_id)
        for frame in ("", "0" * 14, "x" * 15, "0" * 15, "0000000" + "00100000"):
            with self.assertRaises(ValueError): Assembler().receive(frame)


if __name__ == "__main__":
    unittest.main()
