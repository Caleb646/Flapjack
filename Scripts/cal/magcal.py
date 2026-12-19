"""Hard/soft-iron magnetometer calibration from a logged tumble.

    python Scripts/board.py magcal capture [more ...]
    python Scripts/board.py magcal --port COM4 --seconds 90

Reads the FC's uncalibrated body-frame mag log (LOG_DATA type "mag_raw", which
a build with CFG_MAG_RAW_LOG_HZ set emits as Log records; values are milli-uT), fits an
ellipsoid to it, and prints the CFG_MAG_HARD_IRON_UT / CFG_MAG_SOFT_IRON pair
for Firmware/target/cfgs/cfg.h. The firmware applies them as W * (raw - b).

The capture has to see the field from every direction: tumble the complete
airframe, motors and battery fitted, through every orientation, slowly. A fit
from a few tilts about level is ill-conditioned and is refused.

A capture is either text holding those records as link.telemetry.format_log
prints them (a bridge log), or the raw bytes off the port (`board.py bench log
--out FILE`). Or read the FC's debug UART directly with --port.
"""

import argparse
import json
import re
import sys
import time

import numpy as np

# A mag_raw record as format_log prints it: "[DATA] 12.345 CM7 mag_raw:0 {...}".
_LINE = re.compile(r"\bmag_raw:\d+ (\{.*?\})")

# Minimum spread of the sample directions, as the smallest eigenvalue of the
# unit vectors' second-moment matrix. A uniform sphere scores 1/3; samples all
# within ~30 deg of one axis score under 0.03. 0.05 still admits an honest hand
# tumble that under-samples one face.
MIN_COVERAGE = 0.05
MIN_SAMPLES = 100


def parse(lines):
    """Yield (x, y, z) in uT from every mag_raw record in lines."""
    for line in lines:
        for m in _LINE.finditer(line):
            try:
                d = json.loads(m.group(1))
            except json.JSONDecodeError:
                continue
            yield d["x"] / 1000.0, d["y"] / 1000.0, d["z"] / 1000.0


def log_lines(parser, data):
    """The log records among the frames in data, as format_log lines."""
    from link import telemetry as tlm
    return [tlm.format_log(tlm.decode_log(payload))
            for msg_id, payload in parser.feed(data) if msg_id == tlm.MSG_LOG]


def read_capture(path):
    """Lines from a text capture, or records from a raw byte capture."""
    from link.framing import FrameParser
    data = open(path, "rb").read()
    return log_lines(FrameParser(), data) + data.decode("ascii", "ignore").splitlines()


def capture(port, baud, seconds):
    from link.framing import FrameParser
    from link.serial_io import open_port
    ser = open_port(port, baud, timeout=0.2)
    parser = FrameParser()
    lines, end = [], time.monotonic() + seconds
    print(f"[magcal] capturing {port} for {seconds:.0f} s - tumble the airframe now",
          file=sys.stderr)
    while time.monotonic() < end:
        lines += log_lines(parser, ser.read(4096))
    ser.close()
    return lines


def fit(pts, field_ut=None):
    """Return (b, W, residual) with W @ (p - b) on a sphere for every sample p.

    General quadric x'Ax + 2g'x = 1, linear least squares. W is the symmetric
    square root of the normalised A, which is the soft-iron correction with no
    rotation in it - a rotation is not observable from the field magnitude, and
    the symmetric choice leaves the body frame where the alignment put it.

    Scaled so the calibrated magnitude is field_ut, or, without it, the
    geometric mean of the ellipsoid's semi-axes, which keeps the result in uT
    of about the size the part measured.
    """
    x, y, z = pts.T
    D = np.column_stack([x * x, y * y, z * z, 2 * x * y, 2 * x * z, 2 * y * z,
                         2 * x, 2 * y, 2 * z])
    v, *_ = np.linalg.lstsq(D, np.ones(len(pts)), rcond=None)
    A = np.array([[v[0], v[3], v[4]], [v[3], v[1], v[5]], [v[4], v[5], v[2]]])
    g = v[6:9]
    b = -np.linalg.solve(A, g)
    M = A / (1.0 + b @ A @ b)
    evals, evecs = np.linalg.eigh(M)
    if np.any(evals <= 0):
        raise ValueError("the samples do not fit an ellipsoid (too few directions, or "
                         "a disturbance during the capture)")
    radius = field_ut if field_ut else float(np.prod(evals) ** (-1.0 / 6.0))
    W = evecs @ np.diag(np.sqrt(evals)) @ evecs.T * radius
    mags = np.linalg.norm((pts - b) @ W.T, axis=1)
    return b, W, mags - radius


def coverage(pts, b):
    u = pts - b
    u /= np.linalg.norm(u, axis=1, keepdims=True)
    return float(np.linalg.eigvalsh(u.T @ u / len(u))[0])


def cfg_lines(b, W):
    row = lambda r: "{ " + ", ".join(f"{c:.6f}F" for c in r) + " }"
    pad = " " * 47
    return "\n".join([
        f"#define CFG_MAG_HARD_IRON_UT                 {{ {b[0]:.3f}F, {b[1]:.3f}F, {b[2]:.3f}F }}",
        f"#define CFG_MAG_SOFT_IRON                    {{ {row(W[0])}, \\",
        f"{pad}{row(W[1])}, \\",
        f"{pad}{row(W[2])} }}",
    ])


def main(argv=None):
    ap = argparse.ArgumentParser(prog="board.py magcal", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("logs", nargs="*", help="captures holding mag_raw records (text or raw bytes)")
    ap.add_argument("--port", help="capture from the FC's debug UART instead")
    ap.add_argument("--baud", type=int, default=460800)
    ap.add_argument("--seconds", type=float, default=90.0)
    ap.add_argument("--field-ut", type=float, default=None,
                    help="local total field in uT (e.g. from the NOAA calculator) "
                         "to scale the result to; default keeps the measured size")
    args = ap.parse_args(argv)
    if bool(args.logs) == bool(args.port):
        ap.error("give either log files or --port")

    lines = capture(args.port, args.baud, args.seconds) if args.port else [
        line for path in args.logs for line in read_capture(path)]
    pts = np.array(list(parse(lines)))
    if len(pts) < MIN_SAMPLES:
        raise SystemExit(f"[magcal] {len(pts)} mag_raw samples, need {MIN_SAMPLES}: "
                         "is CFG_MAG_RAW_LOG_HZ set and the build at --log-level debug?")

    retry = "tumble through every orientation and retry"
    try:
        b, W, resid = fit(pts, args.field_ut)
    except ValueError as e:
        raise SystemExit(f"[magcal] {e} - {retry}")
    cov = coverage(pts, b)
    radius = float(np.mean(np.linalg.norm((pts - b) @ W.T, axis=1)))
    print(f"[magcal] {len(pts)} samples, coverage {cov:.3f} (sphere 0.333, need {MIN_COVERAGE})")
    print(f"[magcal] field {radius:.2f} uT, residual rms {np.sqrt(np.mean(resid ** 2)):.3f} uT, "
          f"worst {np.max(np.abs(resid)):.3f} uT")
    if cov < MIN_COVERAGE:
        raise SystemExit(f"[magcal] the capture does not cover enough directions for a "
                         f"trustworthy fit - {retry}")
    print(cfg_lines(b, W))
    return 0


if __name__ == "__main__":
    sys.exit(main())
