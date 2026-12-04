"""Stop-and-wait fragments carried in 15-bit optical payloads.

Each frame is transfer_id(2) | index(5) | byte(8). Index zero declares
the envelope's byte count. The envelope is bit_length(16) | padded body |
CRC16/CCITT-FALSE(16), with all multibyte values big-endian. At most 31
envelope bytes fit, leaving 216 original bits. Transfer IDs are modulo four;
application round/session identity must enforce replay protection.
"""
import binascii

MAX_BITS = 216


def _frame(transfer_id, index, value):
    return format(transfer_id, "02b") + format(index, "05b") + format(value, "08b")


def pack(bits, transfer_id):
    if not isinstance(bits, str) or set(bits) - {"0", "1"}:
        raise ValueError("expected a binary bit string")
    if len(bits) > MAX_BITS:
        raise ValueError("message exceeds 216-bit fragment capacity; segmentation is required")
    if type(transfer_id) is not int or not 0 <= transfer_id <= 3:
        raise ValueError("transfer_id must be 0..3")
    padded = bits + "0" * (-len(bits) % 8)
    body = bytes(int(padded[i:i + 8], 2) for i in range(0, len(padded), 8))
    protected = len(bits).to_bytes(2, "big") + body
    envelope = protected + binascii.crc_hqx(protected, 0xffff).to_bytes(2, "big")
    return [_frame(transfer_id, 0, len(envelope))] + [
        _frame(transfer_id, index, value) for index, value in enumerate(envelope, 1)]


def _unpack(envelope):
    protected, checksum = envelope[:-2], envelope[-2:]
    if binascii.crc_hqx(protected, 0xffff) != int.from_bytes(checksum, "big"):
        raise ValueError("fragment envelope CRC mismatch")
    length = int.from_bytes(protected[:2], "big")
    body = protected[2:]
    if length > MAX_BITS or len(body) != (length + 7) // 8:
        raise ValueError("fragment envelope bit length mismatch")
    bits = "".join(format(byte, "08b") for byte in body)
    if "1" in bits[length:]:
        raise ValueError("nonzero fragment envelope padding")
    return bits[:length]


class Assembler:
    """Accept ordered frames, tolerate identical retries, deliver only once.

An invalid frame raises ValueError without advancing receive progress. A header
with a different transfer ID starts a new transfer; same-ID header/data retries
must match. Starting a genuinely new transfer therefore needs a changed ID.
"""
    def __init__(self):
        self.reset()

    def reset(self):
        self.transfer_id = None
        self.byte_count = None
        self._data = bytearray()
        self._delivered = False

    def receive(self, frame):
        if not isinstance(frame, str) or len(frame) != 15 or set(frame) - {"0", "1"}:
            raise ValueError("fragment must be exactly 15 binary bits")
        transfer_id, index, value = int(frame[:2], 2), int(frame[2:7], 2), int(frame[7:], 2)
        if index == 0:
            if not 4 <= value <= 31:
                raise ValueError("envelope byte count must be 4..31")
            if transfer_id == self.transfer_id:
                if value != self.byte_count:
                    raise ValueError("conflicting duplicate header")
                return None
            self.reset()
            self.transfer_id, self.byte_count = transfer_id, value
            return None
        if transfer_id != self.transfer_id:
            raise ValueError("data has no matching transfer header")
        if index > self.byte_count:
            raise ValueError("fragment index exceeds declared envelope")
        if index <= len(self._data):
            if self._data[index - 1] != value:
                raise ValueError("conflicting duplicate fragment")
            return None
        if index != len(self._data) + 1:
            raise ValueError("out-of-order fragment")
        if index == self.byte_count:
            # Validate before committing, so a damaged final byte can be retried.
            bits = _unpack(bytes(self._data) + bytes((value,)))
            self._data.append(value)
            self._delivered = True
            return bits
        self._data.append(value)
        return None
