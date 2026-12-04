import unittest
from optical_comm.codecs import BlueGreen2BitCodec, BlueLevel1BitCodec
from optical_comm.protocol.frame import Frame, Kind, FrameError, FrameCodec, crc4


class CodecTest(unittest.TestCase):
    def test_literal_mapping_and_odd_length(self):
        codec = BlueGreen2BitCodec()
        self.assertEqual(codec.encode("00011011"), ("BLUE_HIGH", "BLUE_LOW", "GREEN_HIGH", "GREEN_LOW"))
        self.assertEqual(codec.decode(codec.encode("10101"), valid_bits=5), "10101")
        with self.assertRaises(ValueError):
            codec.encode("102")
        with self.assertRaises(ValueError):
            codec.decode(("OFF",))

    def test_replace_mapping_without_protocol_changes(self):
        frame = Frame(Kind.WRITE, 2, "101011101")
        wire = FrameCodec().encode(frame)
        for codec in (BlueGreen2BitCodec(), BlueLevel1BitCodec()):
            recovered = codec.decode(codec.encode(wire), valid_bits=len(wire))
            self.assertEqual(FrameCodec().decode(recovered), frame)


class FrameTest(unittest.TestCase):
    def test_wire_layout_of_design_example(self):
        # WRITE to follower 2 with 8 business bits: 2+2+4+8+4 = 20 bits, 10 symbols.
        wire = FrameCodec().encode(Frame(Kind.WRITE, 2, "10110010"))
        self.assertEqual(len(wire), 20)
        self.assertEqual(wire[:2], "00")        # type WRITE
        self.assertEqual(wire[2:4], "10")       # address 2
        self.assertEqual(wire[4:8], "1000")     # length 8
        self.assertEqual(wire[8:16], "10110010")
        self.assertEqual(int(wire[16:], 2), crc4(wire[:16]))
        self.assertEqual(len(BlueGreen2BitCodec().encode(wire)), 10)

    def test_every_kind_round_trips_with_expected_length(self):
        codec = FrameCodec()
        for frame, bits in ((Frame(Kind.WRITE, 3, "1"), 13), (Frame(Kind.READ, 2), 12),
                            (Frame(Kind.REPLY, 2, ""), 12), (Frame(Kind.REPLY, 3, "1" * 15), 27),
                            (Frame(Kind.ACK, 1), 12)):
            with self.subTest(frame=frame):
                wire = codec.encode(frame)
                self.assertEqual(len(wire), bits)
                self.assertEqual(codec.expected_bits(wire[:8]), bits)
                self.assertEqual(codec.decode(wire), frame)

    def test_crc_detects_every_single_bit_error(self):
        codec = FrameCodec()
        wire = codec.encode(Frame(Kind.REPLY, 2, "1010101010"))
        for i in range(len(wire)):
            bad = wire[:i] + str(1 - int(wire[i])) + wire[i + 1:]
            with self.subTest(bit=i):
                with self.assertRaises(FrameError):
                    codec.decode(bad)

    def test_payload_bounds_per_kind(self):
        codec = FrameCodec()
        for frame in (Frame(Kind.WRITE, 2, ""), Frame(Kind.WRITE, 2, "1" * 16),
                      Frame(Kind.READ, 2, "1"), Frame(Kind.ACK, 2, "1"), Frame(Kind.WRITE, 4, "1")):
            with self.subTest(frame=frame):
                with self.assertRaises(FrameError):
                    codec.encode(frame)

    def test_impossible_header_is_rejected_before_payload(self):
        codec = FrameCodec()
        self.assertIsNone(codec.expected_bits("0010"))
        with self.assertRaises(FrameError):
            codec.expected_bits("01" + "10" + "0011")  # READ claiming 3 payload bits
        with self.assertRaises(FrameError):
            codec.decode(codec.encode(Frame(Kind.ACK, 2))[:-1])


if __name__ == "__main__":
    unittest.main()
