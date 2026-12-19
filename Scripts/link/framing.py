"""Sim-link wire framing, shared by the HIL bridge and any host-side tool that
speaks the firmware's binary sim protocol.

Wire frame:  [0xAA][0x55][msg_id][len][payload][crc8]
    crc8: poly 0x07, init 0x00, over (msg_id, len, payload).

Mirrors Firmware/drivers/sim_link/sim_link.c.
"""

MAGIC0 = 0xAA
MAGIC1 = 0x55


def crc8(data: bytes) -> int:
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if (crc & 0x80) else (crc << 1) & 0xFF
    return crc


def frame(msg_id: int, payload: bytes) -> bytes:
    body = bytes([msg_id, len(payload)]) + payload
    return bytes([MAGIC0, MAGIC1]) + body + bytes([crc8(body)])


class FrameParser:
    """Incremental deframer mirroring the FC RX state machine.

    Every byte the FC sends is part of a frame, log lines included (id 7), so
    bytes outside a frame are noise: a link joined mid-frame, or a board still
    running firmware that sent its logs as text. They are dropped, and so is a
    frame that fails its CRC.

    `corrupt` counts the bytes dropped once the stream is in step: two good
    frames back to back, because joined mid-stream, a magic inside a payload
    passes its CRC one time in 256. After that nothing should ever be dropped,
    so any is a fault: two frames interleaved on the wire, or a UART losing
    bytes.
    """

    def __init__(self):
        self.buf = bytearray()
        self.run = 0   # good frames back to back, until in step
        self.corrupt = 0

    def _drop(self, n):
        if n == 0:
            return
        if self.run >= 2:
            self.corrupt += n
        else:
            self.run = 0
        del self.buf[:n]

    def feed(self, data: bytes):
        self.buf += data
        while True:
            i = self.buf.find(b"\xAA\x55")
            if i < 0:
                # Keep a trailing 0xAA in case the magic is split across reads.
                keep = 1 if self.buf[-1:] == b"\xAA" else 0
                self._drop(len(self.buf) - keep)
                return
            if i:
                self._drop(i)
            if len(self.buf) < 4:
                return
            msg_id = self.buf[2]
            length = self.buf[3]
            end = 4 + length + 1
            if len(self.buf) < end:
                return
            payload = bytes(self.buf[4 : 4 + length])
            if crc8(bytes([msg_id, length]) + payload) != self.buf[4 + length]:
                # Rescan from the next byte: the magic may have been payload, and
                # a good frame may start inside the length it claimed.
                self._drop(1)
                continue
            del self.buf[:end]
            self.run = min(self.run + 1, 2)
            yield msg_id, payload
