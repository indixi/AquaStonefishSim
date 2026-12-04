"""Compact optical frame, independent of ROS and modulation.

Wire layout (MSB first):

    type 2 | address 2 | length 4 | payload 0-15 | CRC-4

type     WRITE=00  READ=01  REPLY=10  ACK=11
address  follower id; "to whom" for leader frames, "from whom" for follower frames
length   payload bit count, 0-15
CRC-4    polynomial x^4+x+1 (0x3), init 0, over type+address+length+payload
"""
from dataclasses import dataclass
from enum import IntEnum
from optical_comm.codecs.base import validate_bits

TYPE_BITS = 2
ADDRESS_BITS = 2
LENGTH_BITS = 4
CRC_BITS = 4
HEADER_BITS = TYPE_BITS + ADDRESS_BITS + LENGTH_BITS
MAX_PAYLOAD_BITS = (1 << LENGTH_BITS) - 1
MAX_ADDRESS = (1 << ADDRESS_BITS) - 1


class Kind(IntEnum):
    WRITE = 0  # leader -> follower, carries business bits
    READ = 1   # leader -> follower, asks for business bits
    REPLY = 2  # follower -> leader, carries business bits
    ACK = 3    # follower -> leader, confirms a WRITE


# Allowed payload length per type (inclusive range).
PAYLOAD_RANGE = {
    Kind.WRITE: (1, MAX_PAYLOAD_BITS),
    Kind.READ: (0, 0),
    Kind.REPLY: (0, MAX_PAYLOAD_BITS),
    Kind.ACK: (0, 0),
}


class FrameError(ValueError):
    pass


@dataclass(frozen=True)
class Frame:
    kind: Kind
    address: int
    bits: str = ""


def crc4(bits):
    validate_bits(bits)
    value = 0
    for bit in bits:
        feedback = ((value >> 3) & 1) ^ int(bit)
        value = (value << 1) & 0xF
        if feedback:
            value ^= 0x3
    return value


def _check(kind, address, length):
    if not 0 <= address <= MAX_ADDRESS:
        raise FrameError("address outside 2-bit range")
    low, high = PAYLOAD_RANGE[kind]
    if not low <= length <= high:
        raise FrameError("invalid payload length %d for %s" % (length, kind.name))


class FrameCodec:
    header_bits = HEADER_BITS
    max_payload_bits = MAX_PAYLOAD_BITS

    def encode(self, frame):
        validate_bits(frame.bits)
        try:
            kind = Kind(frame.kind)
        except ValueError as error:
            raise FrameError("invalid frame type") from error
        _check(kind, frame.address, len(frame.bits))
        body = (format(int(kind), "0%db" % TYPE_BITS)
                + format(frame.address, "0%db" % ADDRESS_BITS)
                + format(len(frame.bits), "0%db" % LENGTH_BITS)
                + frame.bits)
        return body + format(crc4(body), "0%db" % CRC_BITS)

    def expected_bits(self, prefix):
        """Total frame length once the header is known, else None.

        Raises FrameError as soon as the header is impossible, so the
        receiver can drop a bad frame without waiting for its end.
        """
        validate_bits(prefix)
        if len(prefix) < HEADER_BITS:
            return None
        kind = Kind(int(prefix[:TYPE_BITS], 2))
        address = int(prefix[TYPE_BITS:TYPE_BITS + ADDRESS_BITS], 2)
        length = int(prefix[TYPE_BITS + ADDRESS_BITS:HEADER_BITS], 2)
        _check(kind, address, length)
        return HEADER_BITS + length + CRC_BITS

    def decode(self, bits):
        expected = self.expected_bits(bits)
        if expected is None or expected != len(bits):
            raise FrameError("incomplete or overlong frame")
        if crc4(bits[:-CRC_BITS]) != int(bits[-CRC_BITS:], 2):
            raise FrameError("CRC mismatch")
        kind = Kind(int(bits[:TYPE_BITS], 2))
        address = int(bits[TYPE_BITS:TYPE_BITS + ADDRESS_BITS], 2)
        return Frame(kind, address, bits[HEADER_BITS:-CRC_BITS])
