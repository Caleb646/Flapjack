"""u-blox UBX encoder: the host side of the SIL's GPS link.

Emits what a u-blox M8 (the BN-880) configured by drivers/gps/gps.c puts on the
FC's GPS UART: one UBX-NAV-PVT per fix and nothing else. The SIL then drives the
real ``Gps_DataReceivedHandler`` -> frame check -> NAV-PVT decode path instead
of injecting a decoded fix. Same reasoning that put RC on real CRSF frames; see
Scripts/sim/crsf.py.

Frame: ``B5 62 | class | id | len (u16 LE) | payload | CK_A CK_B``, where the
checksum is an 8-bit Fletcher over class through the end of the payload
(u-blox M8 protocol spec, section 32.4).

NAV-PVT (class 0x01, id 0x07) is 92 bytes. Coordinates go on the wire as
integers of 1e-7 degree, so :func:`coord_on_wire` is exact: the FC can echo back
precisely what was sent, and the loopback check can be as tight as a double.
``Tests/UnitTest/test_gps.c`` asserts the golden frame from ``python -m sim.ubx``
against the firmware's parser, so this file and the driver cannot drift apart.
"""

import struct

SYNC = b"\xb5\x62"
CLS_NAV, ID_PVT = 0x01, 0x07
PVT_LEN = 92

# NAV-PVT fixType values used here, and the gnssFixOK flag (flags bit 0).
FIX_NONE, FIX_3D = 0, 3
FLAG_GNSS_FIX_OK = 0x01


def checksum(body: bytes) -> bytes:
    """8-bit Fletcher over class, id, length and payload."""
    a = b = 0
    for byte in body:
        a = (a + byte) & 0xFF
        b = (b + a) & 0xFF
    return bytes((a, b))


def frame(cls: int, msg_id: int, payload: bytes) -> bytes:
    body = struct.pack("<BBH", cls, msg_id, len(payload)) + payload
    return SYNC + body + checksum(body)


def coord_on_wire(degrees: float) -> float:
    """The degrees a NAV-PVT carries after quantisation to 1e-7 degree."""
    return round(degrees * 1e7) / 1e7


def nav_pvt(lat: float, lon: float, alt_msl_m: float, vel_ned_mps, sats: int,
            h_acc_m: float, v_acc_m: float, s_acc_mps: float, itow_ms: int = 0,
            fix: bool = True) -> bytes:
    """One UBX-NAV-PVT. Fields the FC does not read are zero.

    ``height`` (above the ellipsoid) is sent equal to ``hMSL``: the FC uses only
    hMSL, and the SIL has no geoid to separate them by.
    """
    vn, ve, vd = (round(v * 1000.0) for v in vel_ned_mps)
    alt_mm = round(alt_msl_m * 1000.0)
    payload = struct.pack(
        "<IHBBBBBBIiBBBBiiiiIIiiiiiIIHB5sihH",
        itow_ms,                     # iTOW, ms
        0, 0, 0, 0, 0, 0,            # year, month, day, hour, min, sec
        0,                           # valid
        0,                           # tAcc
        0,                           # nano
        FIX_3D if fix else FIX_NONE,
        FLAG_GNSS_FIX_OK if fix else 0,
        0,                           # flags2
        sats,
        round(lon * 1e7), round(lat * 1e7),
        alt_mm, alt_mm,              # height, hMSL, mm
        round(h_acc_m * 1000.0), round(v_acc_m * 1000.0),
        vn, ve, vd,                  # velN/E/D, mm/s
        round(((vn * vn) + (ve * ve)) ** 0.5),   # gSpeed
        0,                           # headMot
        round(s_acc_mps * 1000.0),   # sAcc, mm/s
        0,                           # headAcc
        0,                           # pDOP
        0,                           # flags3
        bytes(5),                    # reserved1
        0, 0, 0)                     # headVeh, magDec, magAcc
    assert len(payload) == PVT_LEN
    return frame(CLS_NAV, ID_PVT, payload)


def _c_bytes(data: bytes) -> str:
    return ", ".join(f"0x{b:02X}" for b in data)


if __name__ == "__main__":
    # The golden frame for Tests/UnitTest/test_gps.c.
    golden = nav_pvt(37.6189, -122.3750, 100.0, (3.0, -4.0, 0.5), sats=9,
                     h_acc_m=1.5, v_acc_m=2.5, s_acc_mps=0.2, itow_ms=123456)
    print(f"/* {len(golden)} bytes */")
    print(_c_bytes(golden))
    print(_c_bytes(nav_pvt(0.0, 0.0, 0.0, (0.0, 0.0, 0.0), sats=3,
                           h_acc_m=99.0, v_acc_m=99.0, s_acc_mps=9.0, fix=False)))
