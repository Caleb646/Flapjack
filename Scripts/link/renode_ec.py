"""Client for Renode's External Control server, the clock of a lock-stepped SIL.

`board.py renode` leaves the emulation paused with a server on `ec_port`
(`emulation CreateExternalControlServer`), and the bridge advances it one sensor
tick at a time with `run_for`. Renode's virtual time is then the only clock in
the rig: a slow host stretches a run but cannot change what the FC sees.

Wire format, from Renode's tools/external_control_client (lib/common.h,
lib/connection.c) and src/Renode/Network/ExternalControl/ - all little endian:

    envelope : u16 id (bit 15 set = client-initiated)  u32 payload size
    payload  : u16 command  u8 type  data

Only the three commands lock-step needs are spoken here.
"""

import socket
import struct
import time

_CHECK_VERSION = 0
_RUN_FOR = 1
_GET_TIME = 2

_TYPE_REQUEST = 0
_TYPE_SUCCESS = 2

# Must match ExternalControl's GetVersion.ProtocolVersion, which Renode 1.17.1 has at 0.
_PROTOCOL_VERSION = 0
_CLIENT_INITIATED = 0x8000


class RenodeClock:
    def __init__(self, port: int, host: str = "localhost", connect_timeout: float = 10.0):
        deadline = time.monotonic() + connect_timeout
        while True:
            try:
                self._sock = socket.create_connection((host, port), timeout=connect_timeout)
                break
            except OSError:
                # Renode opens the server a moment after its UART sockets, and
                # the bridge is usually started the instant those are up.
                if time.monotonic() >= deadline:
                    raise
                time.sleep(0.2)
        # A run_for round trip is the whole per-tick overhead (~200 us measured),
        # so Nagle holding back a 17-byte request would dominate it.
        self._sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        # A step blocks for as long as the host takes to emulate it, which on a
        # starved host is unbounded. Waiting is the point of lock-step.
        self._sock.settimeout(None)
        self._id = 0
        self._request(_CHECK_VERSION, struct.pack("<I", _PROTOCOL_VERSION))

    def run_for(self, seconds: float) -> None:
        """Run the emulation for exactly `seconds` of virtual time, then pause."""
        self._request(_RUN_FOR, struct.pack("<Q", round(seconds * 1e9)))

    def now(self) -> float:
        """Renode's virtual time, in seconds."""
        return struct.unpack("<Q", self._request(_GET_TIME)[:8])[0] / 1e9

    def close(self) -> None:
        self._sock.close()

    def _request(self, command: int, data: bytes = b"") -> bytes:
        self._id = (self._id + 1) & ~_CLIENT_INITIATED & 0xFFFF
        payload = struct.pack("<HB", command, _TYPE_REQUEST) + data
        self._sock.sendall(struct.pack("<HI", self._id | _CLIENT_INITIATED, len(payload)) + payload)
        _, size = struct.unpack("<HI", self._recv(6))
        body = self._recv(size)
        reply_command, reply_type = struct.unpack("<HB", body[:3])
        if reply_command != command or reply_type != _TYPE_SUCCESS:
            raise RuntimeError(f"Renode External Control command {command} failed "
                               f"(reply command {reply_command}, type {reply_type}): "
                               f"{body[3:].decode('utf-8', 'replace')}")
        return body[3:]

    def _recv(self, count: int) -> bytes:
        buf = b""
        while len(buf) < count:
            chunk = self._sock.recv(count - len(buf))
            if not chunk:
                raise ConnectionError("Renode closed the External Control connection")
            buf += chunk
        return buf
