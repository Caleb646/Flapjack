"""Bench tools for the real flapjack-v1 board: the debug-UART shell and SWD reads.

    board.py bench log      [--seconds N] [--grep RE] [--out FILE]
    board.py bench shell    status | disarm | crash-report | set-pid AXIS GAIN VALUE
    board.py bench arm      [--hold S] [--wait S] [--no-bias-check] [--imu-capture FILE.csv]
    board.py bench peek     SYMBOL[+OFF] [--count N] [--type u32|i32|f32] [--samples K]
    board.py bench dump     SYMBOL[+OFF] LENGTH FILE
    board.py bench poke     SYMBOL[+OFF] VALUE
    board.py bench profile  [--samples N]
    board.py bench gyro-bias [--samples N]
    board.py bench capture  FILE.csv
    board.py bench imu-capture FILE.csv

The SWD commands attach without halting or resetting the CM7 (profile halts briefly per
sample). Symbols resolve against the ELF that `board.py flash` last wrote, recorded in
Build/<board>/flashed.json; --elf overrides it. See the flapjack-bench skill for when and why.
"""

import argparse
import csv
import json
import re
import struct
import subprocess
import sys
import tempfile
import time
from pathlib import Path

SHELL_CMD_ID = 6

# pcTaskName's offset in FreeRTOS's TCB_t with this port's config (no MPU wrappers).
TCB_NAME_OFFSET = 0x34

# Control_t (tasks/control/control.c): four umsg handles and usLastUpdateTime come first,
# then umsg_rate_gyro_t {timestamp_us, xyz_dps[3]}. gyro-bias checks that the timestamp
# advances, so a changed layout fails loudly instead of reading the wrong words.
CONTROL_GYRO_TS_OFFSET  = 20
CONTROL_GYRO_XYZ_OFFSET = 24

# A gyro this far off zero at rest means the BMI323's boot offset calibration ran while the
# vehicle moved. The estimate then drifts at that rate and the arm gate never opens.
GYRO_BIAS_LIMIT_DPS = 0.5

ARM_RETRY_S = 10.0

# CaptureSample_t in tasks/control/control.c (CFG_FLIGHT_CAPTURE_SAMPLES): change the two
# together. g_FlightCapture is a uint32 count followed by the samples.
CAPTURE_SAMPLE_FMT = "<I3f3f3ff2f2H"
CAPTURE_FIELDS = ["t_us", "gyro_x_dps", "gyro_y_dps", "gyro_z_dps",
                  "sp_x_dps", "sp_y_dps", "sp_z_dps", "pid_x", "pid_y", "pid_z",
                  "thrust", "motor1", "motor2", "servo1_us", "servo2_us"]

# ImuCapture_t in drivers/imu/bmi323.c (CFG_IMU_FIFO_CAPTURE_SAMPLES): change the two together.
# A header of frozen, written, capacity, usFirst, firstBatchFrames, usLast, overflows (u32),
# gyroDpsPerLsb, accelMs2PerLsb (f32), then a ring of raw FIFO frames: accel x,y,z then gyro
# x,y,z as int16, in the die frame with the part's own accel sign (a - g).
IMU_CAPTURE_HEADER = "<7I2f"
IMU_CAPTURE_FRAME = "<6h"
IMU_CAPTURE_WRITTEN_OFFSET = 4
IMU_CAPTURE_CAPACITY_OFFSET = 8
IMU_CAPTURE_NOMINAL_HZ = 3200.0
IMU_CAPTURE_FIELDS = ["t_s", "accel_x_ms2", "accel_y_ms2", "accel_z_ms2",
                      "gyro_x_dps", "gyro_y_dps", "gyro_z_dps"]


class Board:
    def __init__(self, tools, args):
        self.tools = tools
        self.cfg = Path(tools["target_cfg"][args.board]).as_posix()
        self.elf = Path(args.elf) if getattr(args, "elf", None) else self._flashed_elf(args.board)
        self._syms = None

    def _flashed_elf(self, board):
        rec = Path(self.tools["build_root"]) / board / "flashed.json"
        if not rec.exists():
            sys.exit(f"No {rec}: flash with board.py first, or pass --elf.")
        return Path(json.loads(rec.read_text())["elf"])

    def symbol(self, spec):
        """'name', 'name+off' or '0xADDR' -> address."""
        if spec.lower().startswith("0x"):
            return int(spec, 16)
        name, _, off = spec.partition("+")
        if self._syms is None:
            out = subprocess.run([self.tools["nm"], str(self.elf)], capture_output=True,
                                 text=True, check=True).stdout
            self._syms = {}
            for line in out.splitlines():
                parts = line.split()
                if len(parts) == 3:
                    self._syms.setdefault(parts[2], int(parts[0], 16))
        if name not in self._syms:
            sys.exit(f"Symbol {name} not in {self.elf}")
        return self._syms[name] + (int(off, 0) if off else 0)

    def openocd(self, tcl):
        """Run a Tcl script against the running CM7; returns stdout+stderr lines."""
        with tempfile.NamedTemporaryFile("w", suffix=".tcl", delete=False) as f:
            f.write("init\ntargets stm32h7x.cpu0\n" + tcl + "\nexit\n")
            script = f.name
        r = subprocess.run([self.tools["openocd"], "-f", self.cfg, "-f", Path(script).as_posix()],
                           capture_output=True, text=True)
        Path(script).unlink()
        lines = (r.stdout + r.stderr).splitlines()
        if r.returncode != 0:
            sys.exit("openocd failed:\n" + "\n".join(lines[-15:]))
        return lines

    def read_words(self, addr, count, samples=1, interval_ms=100):
        lines = self.openocd(
            f"for {{set i 0}} {{$i < {samples}}} {{incr i}} {{\n"
            f'  echo "WORDS [read_memory {addr:#x} 32 {count}]"\n'
            f"  sleep {interval_ms}\n}}")
        return [[int(w, 16) for w in l.split()[1:]] for l in lines if l.startswith("WORDS ")]

    def addr2line(self, addrs):
        out = subprocess.run([self.tools["addr2line"], "-f", "-s", "-e", str(self.elf)]
                             + [hex(a) for a in addrs], capture_output=True, text=True).stdout
        it = iter(out.splitlines())
        return {a: f"{fn} {loc}" for a, fn, loc in zip(addrs, it, it)}


def as_f32(w):
    return struct.unpack("<f", struct.pack("<I", w))[0]


def gyro_bias(board, samples):
    rows = board.read_words(board.symbol("s_Control") + CONTROL_GYRO_TS_OFFSET, 4, samples)
    stamps = [r[0] for r in rows]
    if any(((b - a) & 0xFFFFFFFF) == 0 or ((b - a) & 0xFFFFFFFF) > 10_000_000
           for a, b in zip(stamps, stamps[1:])):
        sys.exit("s_Control.gyro.timestamp_us is not advancing: is the board running, "
                 "and does CONTROL_GYRO_*_OFFSET still match Control_t?")
    return [sum(as_f32(r[1 + k]) for r in rows) / len(rows) for k in range(3)]


# ── debug UART ───────────────────────────────────────────────────────────────────

class Uart:
    LINE = re.compile(rb"<(\{.*?\})>")

    def __init__(self, port, out=None):
        import serial
        try:
            self.s = serial.Serial(port, 460800, timeout=0.05)
        except serial.SerialException as e:
            sys.exit(f"{e}\n(Access denied usually means board.py gui has the port open.)")
        from link.framing import FrameParser
        self.parser = FrameParser()
        self.buf = b""
        self.out = open(out, "wb") if out else None

    def send(self, cmd):
        from link.framing import frame
        self.s.write(frame(SHELL_CMD_ID, cmd.SerializeToString()))

    def events(self, seconds):
        """Yield (function, msg) for each log line arriving within `seconds`."""
        end = time.time() + seconds
        while time.time() < end:
            d = self.s.read(4096)
            if self.out and d:
                self.out.write(d)
            # Telemetry frames share the wire, and one can land mid-line.
            for _ in self.parser.feed(d):
                pass
            self.buf += self.parser.take_text()
            *done, self.buf = self.buf.split(b"\n")
            for raw in done:
                for m in self.LINE.finditer(raw):
                    try:
                        j = json.loads(m.group(1))
                    except ValueError:
                        continue
                    yield j.get("function", j.get("type", "?")), str(j.get("msg", j))

    def close(self):
        self.s.close()
        if self.out:
            self.out.close()


def _pb():
    from proto import flapjack_pb2
    return flapjack_pb2


def arm_cmd(arm):
    c = _pb().Command()
    c.arm_disarm.arm = arm
    return c


# ── commands ─────────────────────────────────────────────────────────────────────

def cmd_log(a):
    u = Uart(a.port, a.out)
    pat = re.compile(a.grep) if a.grep else None
    try:
        for fn, msg in u.events(a.seconds):
            line = f"{fn}: {msg}"
            if not pat or pat.search(line):
                print(line, flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        u.close()


def cmd_shell(a):
    pb = _pb()
    c = pb.Command()
    replies = 1
    if a.what == "status":
        c.status.SetInParent()
        expect, replies = "Status:", 2   # one line from mission, one from the heartbeat
    elif a.what == "disarm":
        c.arm_disarm.arm = False
        expect = "Shell: arm request 0"
    elif a.what == "crash-report":
        c.crash_report.SetInParent()
        expect = None
    else:
        if len(a.rest) != 3:
            sys.exit("set-pid AXIS GAIN VALUE, e.g. set-pid roll kd 1.39e-5")
        axis, gain, value = a.rest
        c.set_pid.axis = getattr(pb, axis.upper())
        c.set_pid.gain = getattr(pb, gain.upper())
        c.set_pid.value = float(value)
        expect = "Shell: set pid"
    u = Uart(a.port)
    try:
        u.send(c)
        for fn, msg in u.events(2.0):
            if fn != "Heartbeat_Task":
                print(f"{fn}: {msg}")
                if expect and expect in msg:
                    replies -= 1
                    if replies == 0:
                        return
        if expect:
            sys.exit(f"No acknowledgement ('{expect}') within 2 s")
    finally:
        u.close()


def imu_capture_base(b):
    try:
        return b.symbol("g_ImuCapture")
    except SystemExit:
        sys.exit(f"No g_ImuCapture in {b.elf}: build with CFG_IMU_FIFO_CAPTURE_SAMPLES > 0.")


def imu_capture_save(b, base, path):
    """Freezes the ring, saves it as CSV, then clears it so it records again."""
    hdr = struct.calcsize(IMU_CAPTURE_HEADER)
    fsz = struct.calcsize(IMU_CAPTURE_FRAME)
    cap = b.read_words(base + IMU_CAPTURE_CAPACITY_OFFSET, 1)[0][0]
    with tempfile.TemporaryDirectory() as d:
        raw = Path(d) / "imu.bin"
        b.openocd(f"mww {base:#x} 1\nsleep 5\n"
                  f"dump_image {raw.as_posix()} {base:#x} {hdr + cap * fsz:#x}\n"
                  f"mww {base + IMU_CAPTURE_WRITTEN_OFFSET:#x} 0\nmww {base:#x} 0")
        data = raw.read_bytes()
    (_, written, cap, us_first, first_frames, us_last, overflows,
     gyro_lsb, accel_lsb) = struct.unpack_from(IMU_CAPTURE_HEADER, data)
    frames = list(struct.iter_unpack(IMU_CAPTURE_FRAME, data[hdr:hdr + cap * fsz]))
    if written == 0:
        sys.exit("The IMU capture is empty.")
    if written > cap:
        start = written % cap
        frames = frames[start:] + frames[:start]
    else:
        frames = frames[:written]
    span_s = ((us_last - us_first) & 0xFFFFFFFF) / 1e6
    rate = ((written - first_frames) / span_s if span_s > 0 and written > first_frames
            else IMU_CAPTURE_NOMINAL_HZ)
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(IMU_CAPTURE_FIELDS)
        for i, fr in enumerate(frames):
            w.writerow([f"{i / rate:.6f}"] + [f"{v * accel_lsb:.5f}" for v in fr[:3]]
                       + [f"{v * gyro_lsb:.5f}" for v in fr[3:]])
    clipped_a = sum(1 for fr in frames if any(v in (32767, -32768) for v in fr[:3]))
    clipped_g = sum(1 for fr in frames if any(v in (32767, -32768) for v in fr[3:]))
    print(f"{len(frames)} frames at {rate:.1f} Hz ({len(frames) / rate:.2f} s) -> {path}")
    print(f"clipped frames: accel {clipped_a}, gyro {clipped_g}; FIFO overflows: {overflows}")


def cmd_imu_capture(a):
    b = Board(a.tools, a)
    imu_capture_save(b, imu_capture_base(b), a.file)


def cmd_arm(a):
    board = Board(a.tools, a) if (a.imu_capture or not a.no_bias_check) else None
    imu_base = imu_capture_base(board) if a.imu_capture else None
    froze = False
    if not a.no_bias_check:
        bias = gyro_bias(board, 20)
        print("gyro bias dps: " + " ".join(f"{b:+.3f}" for b in bias))
        if max(abs(b) for b in bias) > GYRO_BIAS_LIMIT_DPS:
            sys.exit(f"Refusing to arm: gyro bias over {GYRO_BIAS_LIMIT_DPS} deg/s. Keep the "
                     "vehicle still and reset so the IMU recalibrates.")
    u = Uart(a.port, a.out)
    armed = False
    result = 0
    try:
        deadline = time.time() + a.wait
        next_send = 0.0
        while not armed and time.time() < deadline:
            if time.time() >= next_send:
                u.send(arm_cmd(True))
                next_send = time.time() + ARM_RETRY_S
            for fn, msg in u.events(0.1):
                if fn in ("Mission_Update", "Motors_Arm", "Command_HandleArm") or "ERROR" in msg:
                    print(f"{fn}: {msg}", flush=True)
                armed = armed or (fn == "Motors_Arm" and "Motors armed" in msg)
        if not armed:
            print(f"Not armed within {a.wait:.0f} s.")
            result = 1
        for fn, msg in u.events(a.hold if armed else 0):
            if fn in ("Heartbeat_Task", "Mission_Update") or "ERROR" in msg:
                print(f"{fn}: {msg}", flush=True)
        if armed and imu_base is not None:
            # Frozen before the disarm, so the ring ends on armed data.
            board.openocd(f"mww {imu_base:#x} 1")
            froze = True
    except KeyboardInterrupt:
        print("Interrupted.")
    finally:
        # Every path ends here, and an un-armed board takes a disarm harmlessly.
        disarmed = False
        for _ in range(3):
            u.send(arm_cmd(False))
            for fn, msg in u.events(1.0):
                if fn == "Motors_Disarm" or (fn == "Mission_Update" and "disarmed" in msg):
                    print(f"{fn}: {msg}")
                    disarmed = True
            if disarmed or not armed:
                break
        u.close()
        if armed and not disarmed:
            print("WARNING: no disarm acknowledgement. Check the board NOW.", file=sys.stderr)
            result = 2
    if froze and result != 2:
        imu_capture_save(board, imu_base, a.imu_capture)
    return result


def cmd_peek(a):
    b = Board(a.tools, a)
    rows = b.read_words(b.symbol(a.symbol), a.count, a.samples, a.interval)
    for r in rows:
        if a.type == "f32":
            print(" ".join(f"{as_f32(w):.6g}" for w in r))
        elif a.type == "i32":
            print(" ".join(str(w - (1 << 32) if w & 0x80000000 else w) for w in r))
        else:
            print(" ".join(f"{w:#010x}" for w in r))


def cmd_dump(a):
    b = Board(a.tools, a)
    out = Path(a.file).resolve().as_posix()
    lines = b.openocd(f"dump_image {out} {b.symbol(a.symbol):#x} {int(a.length, 0):#x}")
    print(next((l for l in lines if "dumped" in l), "dump finished"))


def cmd_poke(a):
    b = Board(a.tools, a)
    addr = b.symbol(a.symbol)
    lines = b.openocd(f"mww {addr:#x} {int(a.value, 0):#x}\n"
                      f'echo "WORDS [read_memory {addr:#x} 32 1]"')
    print(next(l for l in lines if l.startswith("WORDS ")).replace("WORDS", f"{addr:#x} ="))


def cmd_profile(a):
    b = Board(a.tools, a)
    tcb = b.symbol("pxCurrentTCB")
    lines = b.openocd(
        f"for {{set i 0}} {{$i < {a.samples}}} {{incr i}} {{\n"
        f"  halt\n"
        f"  set pc [lindex [get_reg pc] 1]\n"
        f"  set t [read_memory {tcb:#x} 32 1]\n"
        f"  set n [read_memory [expr {{$t + {TCB_NAME_OFFSET}}}] 8 12]\n"
        f'  set s ""\n'
        f"  foreach c $n {{ if {{$c == 0}} break; append s [format %c $c] }}\n"
        f'  echo "SAMPLE $pc $s"\n'
        f"  resume\n"
        f"  sleep 23\n}}")
    samples = [l.split(maxsplit=2)[1:] for l in lines if l.startswith("SAMPLE ")]
    samples = [(int(s[0], 16), s[1] if len(s) > 1 else "?") for s in samples]
    n = len(samples)
    tasks = {}
    for _, t in samples:
        tasks[t] = tasks.get(t, 0) + 1
    print(f"{n} samples (rates in the heartbeat dip while this runs)")
    for t, c in sorted(tasks.items(), key=lambda kv: -kv[1]):
        print(f"  {t:<12} {100 * c / n:5.1f}%")
    busy = [pc for pc, t in samples if t != "IDLE"]
    counts = {}
    for pc in busy:
        counts[pc] = counts.get(pc, 0) + 1
    top = sorted(counts, key=lambda pc: -counts[pc])[:10]
    names = b.addr2line(top)
    if top:
        print("hot PCs outside IDLE:")
    for pc in top:
        print(f"  {counts[pc]:3d}  {pc:#010x}  {names.get(pc, '?')}")


def cmd_gyro_bias(a):
    bias = gyro_bias(Board(a.tools, a), a.samples)
    worst = max(abs(x) for x in bias)
    verdict = "ok" if worst <= GYRO_BIAS_LIMIT_DPS else "BAD - reset with the vehicle still"
    print("gyro bias dps: " + " ".join(f"{x:+.3f}" for x in bias) + f"  ({verdict})")
    return 0 if worst <= GYRO_BIAS_LIMIT_DPS else 1


def cmd_capture(a):
    b = Board(a.tools, a)
    try:
        base = b.symbol("g_FlightCapture")
    except SystemExit:
        sys.exit(f"No g_FlightCapture in {b.elf}: build with CFG_FLIGHT_CAPTURE_SAMPLES > 0.")
    count = b.read_words(base, 1)[0][0]
    if count == 0:
        sys.exit("The capture is empty: it fills from the next arm.")
    size = struct.calcsize(CAPTURE_SAMPLE_FMT)
    with tempfile.TemporaryDirectory() as d:
        raw = Path(d) / "capture.bin"
        b.openocd(f"dump_image {raw.as_posix()} {base + 4:#x} {count * size:#x}")
        rows = list(struct.iter_unpack(CAPTURE_SAMPLE_FMT, raw.read_bytes()))
    with open(a.file, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(CAPTURE_FIELDS)
        w.writerows(rows)
    span = ((rows[-1][0] - rows[0][0]) & 0xFFFFFFFF) / 1e6
    print(f"{len(rows)} samples over {span:.2f} s -> {a.file}")


def main(argv, tools):
    ap = argparse.ArgumentParser(prog="board.py bench", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="COM4", help="debug UART")
    ap.add_argument("--board", "-b", default="flapjack-v1")
    ap.add_argument("--elf", help="ELF for symbols (default: the one last flashed)")
    sub = ap.add_subparsers(dest="cmd", required=True)

    p = sub.add_parser("log", help="print log lines")
    p.add_argument("--seconds", type=float, default=10.0)
    p.add_argument("--grep", help="regex on 'function: msg'")
    p.add_argument("--out", help="also save the raw stream here")
    p.set_defaults(fn=cmd_log)

    p = sub.add_parser("shell", help="send one shell command and wait for its acknowledgement")
    p.add_argument("what", choices=["status", "disarm", "crash-report", "set-pid"])
    p.add_argument("rest", nargs="*", help="set-pid: AXIS GAIN VALUE (roll|pitch|yaw|throttle, "
                                           "kp|ki|kd|integral_limit)")
    p.set_defaults(fn=cmd_shell)

    p = sub.add_parser("arm", help="arm (retrying while the gate refuses), hold, always disarm")
    p.add_argument("--hold", type=float, default=8.0, help="seconds armed")
    p.add_argument("--wait", type=float, default=180.0, help="give up arming after this long")
    p.add_argument("--no-bias-check", action="store_true",
                   help="skip the SWD gyro-bias check that runs before arming")
    p.add_argument("--out", help="also save the raw stream here")
    p.add_argument("--imu-capture", metavar="FILE",
                   help="freeze the IMU FIFO capture before the disarm and save it here")
    p.set_defaults(fn=cmd_arm)

    p = sub.add_parser("peek", help="read words from a symbol on the running CM7")
    p.add_argument("symbol", help="name, name+offset or 0xADDR")
    p.add_argument("--count", type=int, default=1)
    p.add_argument("--type", choices=["u32", "i32", "f32"], default="u32")
    p.add_argument("--samples", type=int, default=1)
    p.add_argument("--interval", type=int, default=100, help="ms between samples")
    p.set_defaults(fn=cmd_peek)

    p = sub.add_parser("dump", help="save memory to a file")
    p.add_argument("symbol")
    p.add_argument("length", help="bytes (decimal or 0x)")
    p.add_argument("file")
    p.set_defaults(fn=cmd_dump)

    p = sub.add_parser("poke", help="write one word, e.g. to reset a capture counter")
    p.add_argument("symbol")
    p.add_argument("value")
    p.set_defaults(fn=cmd_poke)

    p = sub.add_parser("profile", help="halt-sample which task and function is running")
    p.add_argument("--samples", type=int, default=120)
    p.set_defaults(fn=cmd_profile)

    p = sub.add_parser("gyro-bias", help="average the rate gyro at rest (run before arming)")
    p.add_argument("--samples", type=int, default=20)
    p.set_defaults(fn=cmd_gyro_bias)

    p = sub.add_parser("capture", help="read the flight capture (CFG_FLIGHT_CAPTURE_SAMPLES) to CSV")
    p.add_argument("file")
    p.set_defaults(fn=cmd_capture)

    p = sub.add_parser("imu-capture",
                       help="read the 3.2 kHz IMU FIFO ring (CFG_IMU_FIFO_CAPTURE_SAMPLES) to CSV")
    p.add_argument("file")
    p.set_defaults(fn=cmd_imu_capture)

    a = ap.parse_args(argv)
    a.tools = tools
    return a.fn(a) or 0
