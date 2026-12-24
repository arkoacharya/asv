"""Split a MAVLink byte stream into whole frames, without decoding them (for the relay).

A frame starts with 0xFD (MAVLink 2) or 0xFE (MAVLink 1); its length follows from the payload
length byte: v2 = 10 header + payload + 2 CRC (+ 13 if the signed flag is set), v1 = 6 + payload
+ 2. The CRC is not checked here: MAVROS checks it, and the relay only has to keep frames whole
so each UDP datagram carries complete packets. Garbage before a magic byte is dropped and
counted.
"""

from typing import List

STX_V2, STX_V1 = 0xFD, 0xFE
SIGNED = 0x01


def frame_length(buf: bytes, i: int = 0):
    """Total length of the frame starting at buf[i], or None if the header is incomplete."""
    stx = buf[i]
    if stx == STX_V2:
        if len(buf) - i < 3:
            return None
        n = 10 + buf[i + 1] + 2
        return n + (13 if buf[i + 2] & SIGNED else 0)
    if stx == STX_V1:
        if len(buf) - i < 2:
            return None
        return 6 + buf[i + 1] + 2
    raise ValueError('not a frame start')


class Framer:
    def __init__(self, max_buffer: int = 65536):
        self.buf = bytearray()
        self.frames = 0
        self.skipped = 0
        self.max_buffer = max_buffer

    def feed(self, data: bytes) -> List[bytes]:
        self.buf += data
        out = []
        while self.buf:
            if self.buf[0] not in (STX_V2, STX_V1):
                j = next((k for k, b in enumerate(self.buf) if b in (STX_V2, STX_V1)), len(self.buf))
                self.skipped += j
                del self.buf[:j]
                continue
            n = frame_length(self.buf)
            if n is None or len(self.buf) < n:
                break
            out.append(bytes(self.buf[:n]))
            del self.buf[:n]
            self.frames += 1
        if len(self.buf) > self.max_buffer:          # cannot happen with valid lengths; never grow
            self.skipped += len(self.buf)
            self.buf.clear()
        return out

    def reset(self):
        """Device reopened: a half frame from before the unplug is garbage now."""
        self.skipped += len(self.buf)
        self.buf.clear()
