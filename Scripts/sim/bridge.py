#!/usr/bin/env python3
"""JSBSim <-> Flapjack HIL bridge.

Pushes synthesized IMU, magnetometer and barometer samples into the emulated
parts on their own sockets, plays a pilot's arm-and-hover stick sequence as real
CRSF frames on the FC's separate RX UART, feeds real UBX NAV-PVT to its GPS UART, and
applies the servo/motor commands the FC sends back to a JSBSim tilt-rotor model.

No sensor value is handed to the firmware pre-decoded any more: the debug UART
carries only the FC's own output (actuators, telemetry, logs, shell).

Timing, on a SIL run, is lock-stepped to Renode's virtual clock: each tick the
bridge pushes that tick's inputs, has Renode run exactly one dt over External
Control, reads what the FC sent during it, and steps the FDM by the same dt. A
slow host makes a run take longer, never different.
Against a real board, or with --no-lockstep, it free-runs instead: inputs are
streamed against wall-clock and the FC replies asynchronously.

Wire format (matches Firmware/tasks/gcs/gcs.c):
    [0xAA][0x55][msg_id][len][payload(protobuf)][crc8]
    crc8: poly 0x07, init 0x00, over (msg_id, len, payload).

The FC's log lines come as frames too (id 7, a Log record); each is echoed to
stdout as one line (link.telemetry.format_log).

Run the sensor/link path WITHOUT a working FDM first:
    python bridge.py --port COM7 --dry-run
Then the full sim:
    python bridge.py --port COM7
"""

import argparse
import collections
import json
import math
import socket
import struct
import sys
import time
from pathlib import Path

from proto import flapjack_pb2, sim_pb2
from link.framing import frame, FrameParser
from link.telemetry import (MSG_ATTITUDE, MSG_POSITION, MSG_GPS_FIX, MSG_BARO, MSG_ORIGIN,
                            MSG_STATUS, MSG_POWER, MSG_HEALTH, MSG_HEARTBEAT, MSG_LOG, TLM_MSGS,
                            MSG_IDS, AXES, decode_log, format_heartbeat, format_log, stream_frame)
from link.telemetry import decode as decode_telemetry
from link.renode_ec import RenodeClock
from link.serial_io import open_port
from sim import crsf
from sim import ubx
from sim import plan as planlib

# --- frame ids (keep in sync with sim_link.h / gcs.h) ----------------
# 1 (SensorData), 2 (RcInput), 5 (Telemetry) and 7 (BaroData) are retired and
# must not be reused: every sensor now reaches the FC on a wire it has to parse
# or a part it has to read. The sim link carries only what the FC sends back,
# plus the shell.
MSG_SERVO = 3
MSG_MOTOR = 4
MSG_SHELL_CMD = 6
# The telemetry ids, 16-27, are in link/telemetry.py.
FRAME_OVERHEAD = 5          # magic, id, length, crc

# --- SIL port map ------------------------------------------------------------
# The SIL wiring never varies, so it is the default rather than six flags on
# every invocation. `board.py renode` puts USART1/3/2 on 4000/4001/4002, and the
# three emulated parts open 4010/4011/4012 themselves from the `port:` properties
# in Scripts/renode/flapjack_h7_cm7.repl. Keep this block in step with that file.
SIL_HOST = "localhost"
SIL_LINK_PORT = 4000
SIL_RC_PORT = 4001
SIL_GPS_PORT = 4002
SIL_IMU_PORT = 4010
SIL_MAG_PORT = 4011
SIL_BARO_PORT = 4012
# Only on a board with a battery monitor (BOARD_SENSORS): the emulated INA226.
SIL_POWER_PORT = 4013
# Only on a board with a second gcs link (GCS_TELEM_UART, USART6 on V4). Mirrors
# TELEM_LINK_BOARDS in Scripts/board.py, which wires it.
SIL_TELEM_PORT = 4003
TELEM_LINK_BOARDS = {"flapjack-v4"}

# Spellings that turn a defaulted wire back OFF, so "run without GPS" and "run
# without RC" stay reachable - they are real test cases (a receiver that never
# appears, a board with no fix), and defaulting them on would have quietly
# removed them.
PORT_OFF = {"none", "off", "no", "false", "-", ""}

# How long a lock-stepped bridge waits for an emulated part to acknowledge a
# sample (SamplePushListener.cs) before deciding Renode has gone. An ack normally
# takes tens of microseconds; this only has to outlast a host stall.
SAMPLE_ACK_TIMEOUT_S = 10.0


def sil_url(port: int) -> str:
    return f"socket://{SIL_HOST}:{port}"


def resolve_ports(args):
    """Fill in the SIL sockets for every wire the caller did not name.

    Only when the FC's own link is a socket, i.e. when this is a SIL run. Against
    a real board the companion wires are separate physical ports that nobody can
    guess, so they stay off unless named - which is also what keeps an existing
    hardware command line behaving exactly as it did.
    """
    if args.port is None:
        args.port = sil_url(SIL_LINK_PORT)
    is_sil = args.port.startswith("socket://")

    wires = [("rc_port", SIL_RC_PORT), ("gps_port", SIL_GPS_PORT),
             ("imu_port", SIL_IMU_PORT), ("mag_port", SIL_MAG_PORT),
             ("baro_port", SIL_BARO_PORT)]
    has_power_monitor = BOARD_SENSORS[args.board][2]
    if has_power_monitor:
        wires.append(("power_port", SIL_POWER_PORT))
    if args.board in TELEM_LINK_BOARDS:
        wires.append(("telem_port", SIL_TELEM_PORT))
    for attr, port in wires:
        value = getattr(args, attr)
        if value is not None and value.strip().lower() in PORT_OFF:
            setattr(args, attr, None)
        elif value is None and is_sil:
            setattr(args, attr, sil_url(port))
    return args


# --- RC channel layout (plan.CHANNELS, which mirrors drivers/rx/rx.h) ---------
RC_MIN, RC_MID, RC_MAX = 1000, 1500, 2000
CH_THROTTLE, CH_AUX1 = planlib.CHANNELS["throttle"], planlib.CHANNELS["aux1"]

# --- JSBSim property map (adjust to match the FDM) ---------------------------
# These are the single place to tweak if the model uses different names.
PROP_PHI = "attitude/phi-rad"
PROP_THETA = "attitude/theta-rad"
PROP_PSI = "attitude/psi-rad"
PROP_P = "velocities/p-rad_sec"
PROP_Q = "velocities/q-rad_sec"
PROP_R = "velocities/r-rad_sec"
# What the gyro reads: the rates above plus jsbsim/systems/SensorGyro.xml's
# bias and noise. Truth stays on PROP_P/Q/R for anything that gates on it.
PROP_GYRO_P = "sensor/gyro/p_rad_sec"
PROP_GYRO_Q = "sensor/gyro/q_rad_sec"
PROP_GYRO_R = "sensor/gyro/r_rad_sec"
PROP_U = "velocities/u-fps"
PROP_V = "velocities/v-fps"
PROP_W = "velocities/w-fps"
PROP_UDOT = "accelerations/udot-ft_sec2"
PROP_VDOT = "accelerations/vdot-ft_sec2"
PROP_WDOT = "accelerations/wdot-ft_sec2"
# Barometer, from JSBSim's own SensorBaro system (vendored into
# jsbsim/systems/). The _true_ variants are the uncorrupted values; switch to
# these post-error ones by turning noise/bias/lag on in that XML, not here.
PROP_BARO_PA = "sensor/baro/presStatic_Pa"
PROP_BARO_TEMP_C = "sensor/baro/temp_C"
# GPS, from JSBSim's SensorGps system. lat/long are GEODETIC - position/lat-gc-*
# is geocentric and differs by ~0.19 deg (about 20 km) at mid latitudes.
PROP_GPS_LAT_RAD = "sensor/gps/lat_rad"
PROP_GPS_LON_RAD = "sensor/gps/long_rad"
PROP_GPS_ALT_M = "sensor/gps/alt_m"
PROP_GPS_VN = "sensor/gps/vNorth_mps"
PROP_GPS_VE = "sensor/gps/vEast_mps"
PROP_GPS_VD = "sensor/gps/vDown_mps"
# The un-corrupted channels SensorGps.xml publishes alongside each noisy one,
# so the FC's ESTIMATE can be gated against truth from the same run.
PROP_GPS_LAT_TRUE = "sensor/gps/lat_true_rad"
PROP_GPS_LON_TRUE = "sensor/gps/long_true_rad"
PROP_GPS_VN_TRUE = "sensor/gps/vNorth_true_mps"
PROP_GPS_VE_TRUE = "sensor/gps/vEast_true_mps"
# Inputs we drive: throttle [0..1] and thrust-vector (tilt) gimbal pitch [rad].
PROP_THROTTLE = ["fcs/throttle-cmd-norm[0]", "fcs/throttle-cmd-norm[1]"]
# Tilt is passed through unmodified: the FDM defines 0 rad as rotors-up, which
# matches the FC's neutral servo angle (drivers/servo/sim.c, centre 1500 us).
PROP_TILT = ["fcs/tilt-cmd-rad[0]", "fcs/tilt-cmd-rad[1]"]

G = 9.81
FT2M = 0.3048
RAD2DEG = 180.0 / math.pi

# --- sensor mounting -------------------------------------------------------
# This link stands in for the parts soldered to the board, and a part has no
# knowledge of the body frame - it reports what its own die sees. So the bridge
# rotates the FDM's body-frame truth INTO the die frame here, and the firmware's
# BMI323_ALIGN / MMC5983_ALIGN rotate it back out (Firmware/common/align.c). That round
# trip is what puts the alignment path on the SIL's critical path; with the
# bridge emitting body frame it was skipped entirely and align.c was exercised
# only by test_align.c.
#
# These duplicate the board headers (Firmware/target/<board>/<board>.h, the
# <PART>_ALIGN macros) ON PURPOSE, and must be kept in step with them by hand. Taking the alignment from the firmware
# instead - by parsing the header, or having the FC report it - would make the
# round trip cancel by construction and assert nothing. Two independent
# statements are what let a mismatch fail the run.
#
# NOTE what this does and does not prove. It exercises the alignment MACHINERY:
# composition order, Align_Apply, the device wiring. It cannot tell you the
# CONSTANT is right - both sides wrong the same way still cancels. The values
# themselves were measured on the real board in a bench tilt test.
#
# Per board: IMU alignment, mag alignment, whether it has a battery monitor (an
# INA226 to push into), and whether it has status LEDs to check (--led-log).
# `--board` picks one.
BOARD_SENSORS = {
    "flapjack-v1": ("FLIP_CW0", "FLIP_CW90", False, False),  # BMI323_ALIGN, MMC5983_ALIGN
    "flapjack-v4": ("FLIP_CW0", "FLIP_CW0", True, True),     # BMI323_ALIGN, IST8310_ALIGN
}

_COS = {0: 1, 90: 0, 180: -1, 270: 0}
_SIN = {0: 0, 90: 1, 180: 0, 270: -1}
# Base rotation each alignment name starts from, as (axis, degrees).
_ALIGN_BASES = {
    "": ("z", 0),
    "FLIP": ("x", 180),
    "ROLL90": ("x", 90),
    "ROLL270": ("x", 270),
    "PITCH90": ("y", 90),
    "PITCH270": ("y", 270),
}


def _rot(axis, deg):
    c, s = _COS[deg], _SIN[deg]
    if axis == "x":
        return ((1, 0, 0), (0, c, -s), (0, s, c))
    if axis == "y":
        return ((c, 0, s), (0, 1, 0), (-s, 0, c))
    return ((c, -s, 0), (s, c, 0), (0, 0, 1))


def _matmul(A, B):
    return tuple(tuple(sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)) for i in range(3))


def align_matrix(name):
    """R for an eSensorAlign_t name, where body = R @ die.

    Same construction as the table in Firmware/common/align.c: the base rotation
    is applied to the sample first, then the yaw. Names read in that order.
    """
    if name.startswith("CW"):
        base_key, yaw = "", int(name[2:])
    else:
        base_key, _, yaw_str = name.partition("_CW")
        yaw = int(yaw_str)
    if base_key not in _ALIGN_BASES or yaw not in _COS:
        raise ValueError(f"unknown sensor alignment {name!r}")
    return _matmul(_rot("z", yaw), _rot(*_ALIGN_BASES[base_key]))


def _transpose(M):
    return tuple(zip(*M))


def _apply(M, v):
    return [sum(M[i][k] * v[k] for k in range(3)) for i in range(3)]


# body -> die is the inverse of the mount. These are orthonormal, so the
# transpose IS the inverse, exactly and without arithmetic. select_board sets
# them before the run.
_IMU_BODY_TO_DIE = None
_MAG_BODY_TO_DIE = None


def select_board(board):
    global _IMU_BODY_TO_DIE, _MAG_BODY_TO_DIE
    imu_align, mag_align, _, _ = BOARD_SENSORS[board]
    _IMU_BODY_TO_DIE = _transpose(align_matrix(imu_align))
    _MAG_BODY_TO_DIE = _transpose(align_matrix(mag_align))

# --- flight GUI feed (--gui-port) -------------------------------------------
# The GUI cannot read the FC itself during a SIL run - the bridge owns that
# wire - so it takes both the FDM's truth and the FC's own telemetry from here,
# on its own UDP port. Fire-and-forget by design: a GUI that is not running, or
# one that has fallen behind, must never pace the sim.
GUI_HOST = "127.0.0.1"
GUI_RATE = 50.0
# Matches SIM_LINK_PORT in Scripts/gui/app.py, which is the other half of this
# link; keep the two in step. On by default because the feed costs a datagram
# nobody has to read - pass --gui-port 0 to turn it off.
GUI_PORT = 5005
# The GUI can also fly the sim: it answers this feed on the same socket, so the
# pair needs no second port and no address to configure - the bridge replies to
# whoever is listening to it. Sticks go stale after GUI_RC_TIMEOUT seconds, so a
# closed or wedged GUI hands control back instead of leaving the last throttle
# latched forever.
GUI_RC_TIMEOUT = 0.5
# The four sticks only. AUX2 used to be here as the flight-mode switch; there is
# one mode now (tasks/mission/mission.c) and nothing reads it. AUX1 is excluded
# for a different reason - see apply_gui_rc.
GUI_RC_CHANNELS = ("roll", "pitch", "yaw", "throttle")

# Loopback tolerance on an echoed GPS coordinate, in degrees. NAV-PVT carries
# integers of 1e-7 deg and the FC scales them into doubles, so the echo is exact
# to double rounding; 1e-9 (0.1 mm) is two orders under one wire LSB, so an
# off-by-one field fails, and a float32 narrowing (~2.2e-6 deg) fails by far.
GPS_COORD_EPS = 1e-9

# Satellite count the synthesized fix reports. Constant, and echoed back in
# GpsFix, so it doubles as a cheap check that NAV-PVT's integer fields
# survive the trip and not just its coordinates.
GPS_SATS = 9

# The accuracies the synthesized NAV-PVT reports, 1-sigma: about what the
# SensorGps.xml noise produces (2.5e-7 rad of latitude is 1.6 m, altitude 3 m,
# velocity 0.1 m/s per axis), and what an M8 reports under open sky. Inside the
# FC's CFG_NAV_GPS_MAX_*_ACC_M gates, so every fix is used.
GPS_H_ACC_M = 2.0
GPS_V_ACC_M = 4.0
GPS_S_ACC_MPS = 0.2

# NAV_VALID_* bits from Firmware/msgs/umsg/defs/nav.json. Duplicated here rather
# than imported because umsg generates C, not Python; keep in step with that file.
NAV_VALID_ATTITUDE = 1 << 0
NAV_VALID_POSITION = 1 << 1
NAV_VALID_VELOCITY = 1 << 2
NAV_VALID_BARO_ALT = 1 << 3

# Gates on the ESTIMATOR, not on the sensor loopback - these compare what the FC
# worked out against what the FDM knows, so unlike the loopback checks there is
# no bit-exact answer and the tolerance is an engineering judgement.
#
# These are set from MEASUREMENT, not from guesswork. Observed maxima over a
# full run, FC estimate against FDM truth, with the sensor error models in
# jsbsim/systems/Sensor*.xml ENABLED (2.0 Pa baro noise + 20 Pa bias +
# 0.05 Pa/s drift, ~1.6 m GPS):
#
#            hover      yaw_step     (noise-free, for reference)
#   alt      0.46 m     0.43 m        0.01 / 0.02 m
#   vz       0.26 m/s   0.28 m/s      0.05 / 0.13 m/s
#   pos      0.00 m     0.00 m        0.01 / 0.05 m
#
# Altitude and climb rate went up ~40x when the noise went on, which is the
# whole point: with perfect sensors those numbers measured roundoff, and ANY
# CFG_ALT_FILTER_K_* would have passed. They now measure how much baro noise the
# complementary filter actually lets through, so they are a real constraint on
# the tuning rather than a formality.
#
# Position went the other way - to zero - because the check is now made against
# the FC's own echoed fix from the SAME telemetry frame, differentially. Noise is
# common to both sides and cancels exactly, which is what leaves the projection
# itself as the only thing being measured.
NAV_ALT_EPS_M = 1.5

# Climb rate is the noisier channel - it is the derivative the accel path
# supplies and the baro only trims - so it gets the loosest gate relative to its
# measured error.
NAV_VZ_EPS_MPS = 1.0

# Horizontal position is the filtered estimate against truth, from arming on;
# it reads 0.85-0.86 m on hover, yaw_step, roll_pitch and alt_hold. Worth knowing about this gate: it is
# only as strong as the trajectory. A plan that barely translates cannot catch north and east being
# swapped, because both are near zero - that needs a plan that actually flies
# somewhere, which none of the current three really do.
NAV_POS_EPS_M = 3.0
NAV_VEL_EPS_MPS = 1.0

# Attitude gates. Both are on FDM TRUTH, not on the estimate: the failure these
# exist for is one where the estimate reads level while the vehicle is not, so
# checking the estimate against itself would pass it.
#
# Departure bound. CFG_ANGLE_MAX_DEG is 30 and no shipped plan commands more than
# half stick, so anything past 45 deg is the vehicle leaving, not the pilot. Kept
# well clear of the commanded range deliberately - plan-specific attitude assertions
# have produced false regressions before, and this is a physics bound, not a tracking
# one.
ATTITUDE_MAX_DEG = 45.0

# Ring-down bound: peak-to-peak over the last ATTITUDE_SETTLE_S of the run. Every
# shipped plan ends with the sticks centred for at least 5 s, so a vehicle that is
# still moving here is one that will not settle - which is the whole signature of
# closing the angle loop on an accel-referenced estimate. Measured separation is
# wide: 0.03-0.13 deg on runs that settle, 0.9-24.9 deg on runs that do not.
ATTITUDE_SETTLE_S = 5.0
ATTITUDE_SETTLE_PKPK_DEG = 3.0

# ...and only while AIRBORNE. Every plan sits on its gear at idle after arming
# and for the start of its climb, and a plan that never raises the throttle
# stick past the climb deadband never leaves it at all. Attitude there is gear
# interaction, not the control loop, and gating on it fails plans for a reason
# that has nothing to do with flight. 1.5 ft is clear of the gear and far below
# any hover this sim reaches.
ATTITUDE_AIRBORNE_FT = 1.5

# Fraction of the nominal tick rate the FC's actuator loop must actually
# achieve for the run to count as a measurement at all.
#
# The SIL was once recorded delivering a steady ~92% of nominal, and that was
# taken as not Renode falling behind. That is not what a loaded host does.
# Measured on one machine with a game and a browser running, the SAME binary
# flying the SAME plan three times in a row achieved 431, 95 and 331 Hz against
# a 400 Hz nominal - a 4.5x spread with no firmware change between runs.
#
# It matters because the est_* gates are not rate-independent: a control loop
# running at a quarter speed banks much further before it corrects, so a
# starved run reports estimator errors that belong to the rig. Below this floor
# the run is reported as having measured nothing, rather than as a verdict.
#
# 0.85, raised from an initial 0.70 that was measurably too lenient. On the
# settle probe, two runs at 489 Hz (122%) came in clean and agreeing - every
# est_* gate under 3.1 deg, CV 0.05-0.24 between them - while a run at 292 Hz
# (73%) DEPARTED, 24 deg peak-to-peak with the sticks centred, and passed the
# 0.70 floor on its way to being read as a result. 0.85 still admits that
# recorded 0.92 normal delivery.
#
# A run rejected here is not necessarily noise. A departure at reduced rate is a
# real dynamic result about how little margin the tune has - it
# just cannot be read as a measurement of the ESTIMATOR, because the
# vehicle is no longer flying the manoeuvre the phase asked for. Look at what a
# rejected run did before discarding it.
CONTROL_RATE_FLOOR = 0.85

# A plan run whose FC has not armed by this much sim time fails rather than
# waiting forever. The latest any plan arms is ~11 s (usb_then_battery).
ARM_TIMEOUT_S = 60.0

# Loopback tolerance for the baro round trip, in Pa. The chain is bridge float32
# -> emulated BMP390 inverse compensation -> 24-bit ADC counts -> bmp390.c's
# float32 compensation, whose worst error over -20..60 C and 50..115 kPa
# measures 0.016 Pa. This is ~30x that, and still three orders of magnitude
# below what any real decode fault would cost.
BARO_PA_EPS = 0.5

# --- battery monitor checks (boards with an INA226) ---------------------------
# The FC's "battery connected" threshold, POWER_BATTERY_MIN_V in
# Firmware/devices/power.c. Duplicated on purpose, like the alignments: a check
# that read the firmware's own number would agree with any value it held.
BATTERY_PRESENT_V = 5.5
# The FC counts a battery present after 3 good reads 50 ms apart, which span two
# intervals, so an arm edge sooner than this after the battery appeared means the
# gate was skipped.
BATTERY_SEEN_S = 0.1
# How long after a pushed change the FC's log line must arrive: its debounce
# (3 reads to appear, 10 to go, one poll for a fault) plus log latency.
POWER_LOG_DEADLINE_S = {
    "battery connected": 1.0,
    "battery gone": 1.5,
    "ext5v overloaded": 0.5,
    "ext5v recovered": 0.5,
}
# --- status LED checks (boards with LEDs, --led-log) -------------------------
# The patterns Leds_Update drives, on LED_PERIOD_MS steps
# (Firmware/tasks/leds/leds.c), duplicated on purpose. SETTLE is the
# slack after a state change: one step plus the FC's own latency.
LED_SETTLE_S = 0.3
# Longest a disarmed green may hold one level: 1 Hz not ready, 4 Hz ready.
LED_GREEN_DISARMED_MAX_HOLD_S = 0.55
# Longest red may hold one level while blinking at 2 Hz for a fault.
LED_RED_FAULT_MAX_HOLD_S = 0.3
# Red is allowed to blink this long after arming before it must be off.
LED_RED_ARMED_GRACE_S = 1.0
# A +5V_EXT fault must last this long before red is required to show it: the
# LED task samples the power topic once per step, so a short one can be missed.
LED_FAULT_MIN_S = 0.6

# The FC's log text for each, from Firmware/tasks/power/power_task.c.
POWER_LOG_TEXT = {
    "Battery connected": "battery connected",
    "Battery gone": "battery gone",
    "+5V_EXT overloaded": "ext5v overloaded",
    "+5V_EXT recovered": "ext5v recovered",
}

# Reference Earth field in NED, ~60 deg inclination, 0 declination, in GAUSS.
# A magnitude rather than a unit vector because the field now goes into an
# emulated MMC5983 with a real +/-8 G full scale: a unit vector would assert
# that Earth saturates the part, and mmc5983.c's normalise-to-full-scale would
# hand the estimator a vector 16x too long. 0.50 G (50 uT) is a representative
# mid-latitude total field. Nothing downstream depends on the magnitude -
# MadgwickFilter_Update_9DOF_ renormalises - but the SCALE is now a real,
# testable property of the path rather than an assumption.
_INCL = math.radians(60.0)
_B_GAUSS = 0.50
B_NED = tuple(_B_GAUSS * c for c in (math.cos(_INCL), 0.0, math.sin(_INCL)))

# Hard- and soft-iron distortion of the airframe, in the BODY frame: the part
# reads MAG_SOFT_IRON @ B + MAG_HARD_IRON_G. Of the size a small airframe's
# motors and battery produce (hard iron a fifth of Earth's field, soft iron a
# few percent), and soft iron symmetric because induced magnetisation is. The
# sim build carries the exact inverse as CFG_MAG_HARD_IRON_UT /
# CFG_MAG_SOFT_IRON (Firmware/target/cfgs/cfg.h), so every SIL flight runs the
# calibrated path, and a `--tumble` capture gives `board.py magcal` a known
# answer to recover. Change one, change the other.
MAG_HARD_IRON_G = (0.08, -0.05, 0.12)
MAG_SOFT_IRON = ((1.05, 0.03, -0.02),
                 (0.03, 0.96, 0.04),
                 (-0.02, 0.04, 1.02))

# --tumble: whole revolutions of roll and yaw, and whole cycles of a +/-81 deg
# pitch swing, per this many seconds, so the sweep ends exactly where it began.
# Roll is fastest because it is what carries body z around the sphere.
TUMBLE_ROLL_PERIOD_S = 12.0
TUMBLE_PITCH_PERIOD_S = 20.0
TUMBLE_YAW_PERIOD_S = 30.0
TUMBLE_PITCH_AMP = math.radians(81.0)


def dcm_body_from_ned(phi, theta, psi):
    cphi, sphi = math.cos(phi), math.sin(phi)
    cth, sth = math.cos(theta), math.sin(theta)
    cpsi, spsi = math.cos(psi), math.sin(psi)
    return (
        (cth * cpsi, cth * spsi, -sth),
        (sphi * sth * cpsi - cphi * spsi, sphi * sth * spsi + cphi * cpsi, sphi * cth),
        (cphi * sth * cpsi + sphi * spsi, cphi * sth * spsi - sphi * cpsi, cphi * cth),
    )


def synthesize_sensors(phi, theta, psi, p, q, r, u, v, w, udot, vdot, wdot):
    """Return (accel[3] m/s^2, gyro[3] deg/s, mag[3] gauss) in each part's DIE frame.

    Two conversions separate what a part reports from what the FC wants, and
    both are undone in Firmware/devices/imu.c:

    1. Sign. Accelerometer = specific force as a real part measures it (a - g).
       Gravity points down, which is +z in FRD, so LEVEL & STILL is (0, 0, -9.81)
       in BODY frame - a part reads +1g along whichever axis points up, and FRD z
       points down. This is also the sign JSBSim's own accelerometer model uses
       (measured at -9.800 against this function's former
       +9.789), so the two now agree instead of differing by a sign on Z. If your
       FDM's signs differ, this is the one place to flip.

    2. Frame. A sensor knows nothing about the body frame, so the body-frame
       values computed here are rotated into each die's own frame on the way
       out - see _IMU_BODY_TO_DIE above.
    """
    R = dcm_body_from_ned(phi, theta, psi)
    # Body linear acceleration, minus gravity projected into body.
    g_body = (-G * math.sin(theta), G * math.sin(phi) * math.cos(theta), G * math.cos(phi) * math.cos(theta))
    # udot/vdot/wdot are derivatives seen from the rotating body frame. An
    # accelerometer feels inertial acceleration, which adds omega x v. Without it
    # a 54 deg/s turn at 7.6 m/s reads 7.2 m/s^2 of sideways force that JSBSim's
    # own force total puts at zero.
    a_lin = ((udot + q * w - r * v) * FT2M,
             (vdot + r * u - p * w) * FT2M,
             (wdot + p * v - q * u) * FT2M)
    accel = [a_lin[k] - g_body[k] for k in range(3)]
    gyro = [p * RAD2DEG, q * RAD2DEG, r * RAD2DEG]
    mag = [sum(R[k][j] * B_NED[j] for j in range(3)) for k in range(3)]
    mag = [sum(MAG_SOFT_IRON[k][j] * mag[j] for j in range(3)) + MAG_HARD_IRON_G[k]
           for k in range(3)]
    # Body -> die. Last step, so everything above stays readable as body frame.
    # A part whose own axes are left-handed (MMC5983, IST8310) is mirrored
    # back in its Renode model, the way the real part would be.
    mag_die = _apply(_MAG_BODY_TO_DIE, mag)
    return (_apply(_IMU_BODY_TO_DIE, accel),
            _apply(_IMU_BODY_TO_DIE, gyro),
            mag_die)


def as_f32(x: float) -> float:
    """Round to IEEE 754 binary32, i.e. to exactly what a protobuf float carries.

    The loopback check compares the FC's echo against what was sent; both hops
    are binary32, so rounding here makes that comparison exact instead of
    approximate.
    """
    return struct.unpack("f", struct.pack("f", x))[0]


# --- sensor pushes ----------------------------------------------------------
# None of these are sim-link frames. They go to the Renode peripheral models
# (Scripts/renode/*.cs), not to the FC, and the FC reads the values back over
# emulated SPI through its real drivers. Each is 0xAA 0x55 then a little-endian
# float32 payload; SamplePushListener.cs resynchronises on the header, so a
# bridge that starts mid-stream is fine.
#
# The values are the same die-frame physical quantities the sim link used to
# carry - devices/imu.c and devices/mag.c undo the die rotation exactly as they
# do on hardware - so there is nothing extra to compute here.


# Largest finite IEEE 754 binary32. struct.pack("<f") raises OverflowError above
# it, and a diverging FDM reaches that long before it reaches inf.
FLOAT32_MAX = 3.4028234663852886e38


def packs_as_f32(values) -> bool:
    """True when every value survives struct.pack("<f") without raising.

    isfinite() alone is NOT enough, and that is the whole reason this exists: a
    diverged FDM hands back finite doubles far outside binary32's range - 1e40
    is perfectly finite - which pass an isfinite() guard and then raise inside
    the encoder anyway. That crash takes Checks.report() with it and hides the
    run's verdict behind a traceback in a sensor pusher.
    """
    return all(math.isfinite(v) and abs(v) <= FLOAT32_MAX for v in values)


def make_imu_push(accel, gyro) -> bytes:
    """accel xyz (m/s^2, specific force) then gyro xyz (deg/s), IMU die frame."""
    return struct.pack("<BB6f", 0xAA, 0x55, *accel, *gyro)


def tumble(t, duration, phi0, theta0, psi0):
    """Attitude (rad) and body rates (rad/s) t seconds into a --tumble sweep.

    Euler angles offset from the held initial condition, with the body rates
    that carry them, so the FC's attitude estimate follows the sweep instead of
    being torn away from it and can settle and arm as soon as it ends.
    """
    tau = 2.0 * math.pi * t / duration
    k_roll = max(1, round(duration / TUMBLE_ROLL_PERIOD_S))
    k_pitch = max(1, round(duration / TUMBLE_PITCH_PERIOD_S))
    k_yaw = max(1, round(duration / TUMBLE_YAW_PERIOD_S))
    w = 2.0 * math.pi / duration
    phi = phi0 + k_roll * tau
    theta = theta0 + TUMBLE_PITCH_AMP * math.sin(k_pitch * tau)
    psi = psi0 + k_yaw * tau
    dphi, dpsi = k_roll * w, k_yaw * w
    dtheta = TUMBLE_PITCH_AMP * k_pitch * w * math.cos(k_pitch * tau)
    p = dphi - dpsi * math.sin(theta)
    q = dtheta * math.cos(phi) + dpsi * math.sin(phi) * math.cos(theta)
    r = -dtheta * math.sin(phi) + dpsi * math.cos(phi) * math.cos(theta)
    return phi, theta, psi, p, q, r


def make_mag_push(mag) -> bytes:
    """Field xyz in GAUSS, MAG die frame. The model scales to the part's
    +/-8 G full scale and packs the 18-bit unsigned counts."""
    return struct.pack("<BB3f", 0xAA, 0x55, *mag)


def make_power_push(bus_v, current_a, ext5v_fault) -> bytes:
    """Battery bus volts, current (A, positive discharging) and the +5V_EXT
    fault flag, for the emulated INA226. The model turns them into the
    registers ina226.c reads and drives EXT_FAULT from the flag."""
    return struct.pack("<BB3f", 0xAA, 0x55, bus_v, current_a, 1.0 if ext5v_fault else 0.0)


def make_baro_push(pressure_pa, temperature_c) -> bytes:
    """Static pressure (Pa) and temperature (degC). The model inverts the
    BMP390 compensation polynomial to find the raw counts bmp390.c will turn
    back into these."""
    return struct.pack("<BB2f", 0xAA, 0x55, pressure_pa, temperature_c)


def make_gui_packet(sim_t, euler_rad, truth_alt_m, fc, servo_rad, motor,
                    truth_vel_ned=None) -> bytes:
    """One JSON datagram of sim state for the flight GUI.

    This feeds a display, not the firmware, so it carries display units rather
    than the wire's: degrees, and altitude in metres positive UP (the wire is
    radians and NED, down positive). `nav` is null until the FC's first
    Attitude, Position and Status, so the GUI can tell "no estimate yet" from
    "estimate of 0".

    `truth.alt` and `nav.alt` share the FC's own pressure datum as their zero -
    see _Checks.nav_alt_datum_m - which is what makes the two comparable on one
    set of axes.
    """
    phi, theta, psi = euler_rad
    state = {
        "t": round(sim_t, 4),
        "truth": {
            "roll": phi * RAD2DEG,
            "pitch": theta * RAD2DEG,
            "yaw": psi * RAD2DEG,
            "alt": truth_alt_m,
        },
        "nav": None,
        # Horizontal velocity, m/s NED. The guidance loop commands this
        # directly now, so a run cannot be judged without seeing it.
        "vel": list(truth_vel_ned) if truth_vel_ned else None,
        "servo": [a * RAD2DEG for a in servo_rad],
        "motor": list(motor),
    }
    att, pos, status = fc.attitude, fc.position, fc.status
    if att is not None and pos is not None and status is not None:
        state["nav"] = {
            "roll": att.euler[0],
            "pitch": att.euler[1],
            "yaw": att.euler[2],
            # NED, down positive - the same negation the nav gate makes.
            "alt": -pos.pos_ned[2],
            "valid": status.nav_valid,
            "armed": status.armed,
        }
    return json.dumps(state).encode("ascii")


def poll_gui_rc(sock):
    """The newest stick positions the GUI has sent (None if it sent none), and
    the frames it sent for the FC (shell commands, which start with the frame
    magic rather than '{').

    Drains the queue rather than reading one datagram: only the newest sticks
    matter, an older one is a position the pilot has already moved off.
    """
    latest, frames = None, []
    while True:
        try:
            data, _ = sock.recvfrom(512)
        except OSError:
            # Either nothing pending (the socket is non-blocking) or Windows
            # reporting an earlier send's ICMP port-unreachable as
            # WSAECONNRESET. Neither is a datagram.
            break
        if data[:1] == frame(0, b"")[:1]:
            frames.append(data)
            continue
        try:
            rc = json.loads(data).get("rc")
        except (ValueError, AttributeError):
            continue
        if isinstance(rc, dict):
            latest = rc
    return latest, frames


def apply_gui_rc(channels, rc):
    """Overwrite the GUI-driven channels in `channels` (us), leaving the rest.

    AUX1 is deliberately not one of them: the arm switch stays with the bridge's
    arming gesture, so the FC's interlock is exercised the same way whether or
    not a GUI is attached.
    """
    for name in GUI_RC_CHANNELS:
        us = rc.get(name)
        if us is not None:
            channels[planlib.CHANNELS[name]] = max(RC_MIN, min(RC_MAX, int(us)))


def rc_channels(throttle_norm: float, armed: bool) -> list:
    """The 16 stick positions, in microseconds, a pilot would be holding."""
    ch = [RC_MID] * 16
    ch[CH_THROTTLE] = int(RC_MIN + throttle_norm * (RC_MAX - RC_MIN))
    ch[CH_AUX1] = RC_MAX if armed else RC_MIN  # arm switch high
    return ch


# climb_mps is checked on a moving average of truth climb rate, not the raw
# sample. The altitude loop chases baro noise through the estimate, so true
# climb rate carries ~0.06 m/s sigma of zero-mean jitter in every hold. Raw, a
# 0.20 limit sat at that noise's tail and passed or failed by luck (0.199-0.204
# on one seed); widened past the tail it would pass a climb 30% slow. A 1 s
# average keeps the gate on tracking. The window runs across the settle into
# the hold, so it is full from the first hold sample.
CLIMB_GATE_AVG_S = 1.0


class _Gates:
    """Per-phase PASS/FAIL criteria, evaluated against FDM TRUTH as the run goes.

    _Checks below asserts what is true of any correct flight. This asserts what
    is true of THIS plan: that while the sticks were held still, the vehicle
    tracked what they were asking for and did not drift.

    Three properties are deliberate:

    **The reference comes from the plan, not from the FC.** `plan.commanded()`
    turns stick microseconds into the angle/rate/climb the firmware should be
    closing on. Comparing the FC's own setpoint echo against the FC's own
    estimate would pass a vehicle that is confidently wrong - the same argument
    as gating on truth.

    **Every sample counts, not just the last one.** A gate is checked on each
    tick of the hold window, so a bank that holds on average but breaks briefly
    still fails. That is what "maintains the climb AND the roll" has to mean.

    **A gate with no samples is a failure, not a pass.** A phase shorter than a
    tick, or a plan that aborted before reaching it, must not report green.
    """

    def __init__(self, flight_plan, keep_going=False, report_path=None,
                 trace_path=None):
        self.plan = flight_plan
        self.keep_going = keep_going
        self.report_path = report_path
        # Per-sample commanded-vs-truth trace. Off by default; it is a
        # CALIBRATION tool, not part of the verdict. `worst` and the time it
        # happened cannot tell a slow settle from an overshoot that recovers,
        # and those two want opposite fixes - a longer settle, or a gain.
        self.trace = None
        if trace_path:
            self.trace = open(trace_path, "w", buffering=1)
            self.trace.write("t,phase,window,roll_cmd,roll,pitch_cmd,pitch,"
                             "yawrate_cmd,yawrate,climb_cmd,climb,alt,est_roll,est_pitch,est_yaw,vdot,wdot,heading,residual,"
                             "sp_roll,sp_pitch,sp_yaw\n")
        self.enabled = bool(flight_plan is not None and flight_plan.phases)
        self.abort = False
        self.first = None            # first violation, as a dict
        self.cur = None              # phase being flown
        self.entry = None            # (alt_m, heading_deg, plan_t) at hold entry
        self.last = None             # most recent truth sample within the hold
        self.climb_buf = collections.deque()   # (plan_t, climb) in the last CLIMB_GATE_AVG_S
        self.climb_sum = 0.0
        # phase name -> gate name -> accumulator
        self.acc = {}
        # Per-phase max of the FC's own innovation (Attitude.accel_residual_deg).
        # Reported, never gated: it is the hardware-side counterpart of the est_*
        # gates, and the point of carrying it here is to calibrate it AGAINST them
        # on the one rig where both are visible at once.
        self.residual = {}
        if self.enabled:
            for ph in flight_plan.phases:
                self.acc[ph.name] = {
                    g: {"worst": 0.0, "limit": gate.tol, "n": 0, "t": None,
                        "target": None, "actual": None, "summary": gate.is_summary}
                    for g, gate in ph.gates.items()
                }

    def _violate(self, phase, gate, plan_t, target, actual, err, tol):
        rec = self.acc[phase][gate]
        if err > rec["worst"]:
            rec.update(worst=err, t=plan_t, target=target, actual=actual)
        if err <= tol:
            return
        if self.first is None:
            self.first = {"phase": phase, "gate": gate, "t": plan_t,
                          "target": target, "actual": actual, "err": err, "tol": tol}
            # Loud, and at the moment it happens - not folded into a summary
            # minutes of log-spam later. The run stops here unless told not to,
            # so this line is the last thing on the terminal.
            # flush because stdout block-buffers the moment it is redirected
            # to a file - which is every CI run and every backgrounded run.
            # Unbuffered, this line lands minutes later beside the summary,
            # which is the exact failure it exists to avoid.
            print(f"\n[gate] VIOLATION {phase}/{gate} at plan t={plan_t:.2f}s: "
                  f"expected {target:+.3f}, measured {actual:+.3f}, "
                  f"error {err:.3f} > tol {tol:.3f}", flush=True)
            if not self.keep_going:
                print("[gate] aborting the run - pass --keep-going to survey the "
                      "remaining phases instead", flush=True)
                self.abort = True

    # est_* gate -> which euler component, in both the FC's array and the
    # truth dict below.
    _EST_IDX = {"est_roll_deg": 0, "est_pitch_deg": 1, "est_yaw_deg": 2}
    _EST_TRUTH = ("roll_deg", "pitch_deg", "heading_deg")

    def update(self, plan_t, channels, truth, est=None, residual=None, sp=None):
        """Evaluate the active phase's gates against one truth sample.

        `est` is the FC's own euler estimate in degrees, or None when no
        telemetry has arrived yet or NAV_VALID_ATTITUDE is clear. None
        leaves the est_* gates with no samples, which reports NOT RUN and
        fails - an estimate gate that quietly skipped would be worthless.

        `sp` is the FC's attitude setpoint in degrees, traced only, so the
        trace shows attitude tracking (est against sp) apart from the stick
        shaping (cmd against sp).
        """
        if not self.enabled:
            return
        ph = self.plan.phase_at(plan_t)
        if ph is not self.cur:
            self._close()
            self.cur, self.entry, self.last = ph, None, None
            self.climb_buf.clear()
            self.climb_sum = 0.0

        self.climb_buf.append((plan_t, truth["climb_mps"]))
        self.climb_sum += truth["climb_mps"]
        while self.climb_buf[0][0] <= plan_t - CLIMB_GATE_AVG_S:
            self.climb_sum -= self.climb_buf.popleft()[1]

        if self.trace is not None and ph is not None:
            c = planlib.commanded(channels)
            e = tuple(f"{v:.3f}" for v in est) if est is not None else ("", "", "")
            res = "" if residual is None else f"{residual:.3f}"
            s = tuple(f"{v:.3f}" for v in sp) if sp is not None else ("", "", "")
            self.trace.write(
                f"{plan_t:.3f},{ph.name},{'hold' if ph.holding(plan_t) else 'settle'},"
                f"{c['roll_deg']:.3f},{truth['roll_deg']:.3f},"
                f"{c['pitch_deg']:.3f},{truth['pitch_deg']:.3f},"
                f"{c['yaw_rate_dps']:.3f},{truth['yaw_rate_dps']:.3f},"
                f"{c['climb_mps']:.3f},{truth['climb_mps']:.3f},{truth['alt_m']:.3f},{e[0]},{e[1]},{e[2]},{truth['vdot_mps2']:.4f},{truth['wdot_mps2']:.4f},{truth['heading_deg']:.3f},{res},{s[0]},{s[1]},{s[2]}\n")

        if ph is None or not ph.holding(plan_t):
            return

        if residual is not None:
            r = self.residual.setdefault(ph.name, {"max": 0.0, "sum": 0.0, "n": 0})
            r["max"] = max(r["max"], residual)
            r["sum"] += residual
            r["n"] += 1

        if self.entry is None:
            self.entry = (truth["alt_m"], truth["heading_deg"], plan_t)
        self.last = (truth["alt_m"], truth["heading_deg"], plan_t)

        cmd = planlib.commanded(channels)
        for name, gate in ph.gates.items():
            if gate.is_summary:
                continue
            if gate.is_estimate:
                if est is None:
                    continue
                i = self._EST_IDX[name]
                target = truth[self._EST_TRUTH[i]]
                actual = est[i]
                # Wrapped: heading is 0..360 on one side and may be -180..180 on
                # the other, so a raw difference reads ~360 for two values that
                # agree. Roll wraps at +/-180 for the same reason. Pitch cannot
                # wrap in practice, but taking the same path keeps one rule.
                err = abs(_wrap180(actual - target))
            else:
                target = cmd[name] if gate.target == "cmd" else gate.target
                if name == "climb_mps":
                    actual = self.climb_sum / len(self.climb_buf)
                else:
                    actual = truth[name]
                err = abs(actual - target)
            self.acc[ph.name][name]["n"] += 1
            self._violate(ph.name, name, plan_t, target, actual, err, gate.tol)

    def _close(self):
        """Evaluate the finished phase's drift gates across its whole hold."""
        if self.cur is None or self.entry is None or self.last is None:
            return
        a_alt, a_hdg, a_t = self.entry
        b_alt, b_hdg, b_t = self.last
        span = max(b_t - a_t, 1e-6)
        for name, gate in self.cur.gates.items():
            if not gate.is_summary:
                continue
            if name == "alt_drift_m":
                actual = b_alt - a_alt
            else:   # heading_drift_dps - wrapped, so 359 -> 1 is 2 deg, not 358
                actual = _wrap180(b_hdg - a_hdg) / span
            self.acc[self.cur.name][name]["n"] += 1
            self._violate(self.cur.name, name, b_t, 0.0, actual,
                          abs(actual), gate.tol)

    def _report_residual(self):
        """Print the FC's own innovation next to the est_* gates it stands in for.

        Not a verdict. This is the calibration a truth-free cross-check needs: the
        est_* gates need FDM truth and so exist only here, while this number is
        computed on board and survives to hardware. Reading the two side by side
        over a run where the fault is known to fire is the only way to learn what
        value of it means "the estimate is being dragged".
        """
        if not self.residual:
            return
        print(f"[gate] {'phase':<22}{'residual max':>14}{'mean':>9}{'n':>7}")
        for ph in self.plan.phases:
            r = self.residual.get(ph.name)
            if r is None or r["n"] == 0:
                continue
            print(f"[gate] {ph.name:<22}{r['max']:>14.3f}{r['sum'] / r['n']:>9.3f}{r['n']:>7}")

    def report(self) -> int:
        """Print the phase x gate table, write the JSON artifact, return an exit code."""
        if not self.enabled:
            return 0
        self._close()

        rows, failed, no_data, unreached = [], 0, 0, []
        for ph in self.plan.phases:
            gates = self.acc[ph.name]
            if not gates:
                continue
            if all(rec["n"] == 0 for rec in gates.values()):
                unreached.append(ph.name)
            for name, rec in gates.items():
                if rec["n"] == 0:
                    state = "NOT RUN"
                    no_data += 1
                elif rec["worst"] > rec["limit"]:
                    state = "FAIL"
                    failed += 1
                else:
                    state = "PASS"
                rows.append((ph.name, name, rec["worst"], rec["limit"], rec["n"], state))

        print()
        print("[gate] ------------------------------------------------------------")
        print(f"[gate] {'phase':<22}{'gate':<16}{'worst':>8}{'limit':>8}{'n':>7}")
        for phase, name, worst, limit, n, state in rows:
            print(f"[gate] {phase:<22}{name:<16}{worst:>8.3f}{limit:>8.3f}{n:>7}  {state}")
        if unreached:
            print(f"[gate] not reached: {', '.join(unreached)}")
        self._report_residual()
        if self.first is not None:
            f = self.first
            print(f"[gate] FIRST FAILURE  {f['phase']}/{f['gate']} at plan t={f['t']:.2f}s")
            print(f"[gate]   expected {f['target']:+.3f}, measured {f['actual']:+.3f}, "
                  f"error {f['err']:.3f} > tol {f['tol']:.3f}")

        # A gate that never ran is a failure. A plan can only get quieter by
        # accident - a phase shorter than a tick, an abort upstream - and a
        # green line for a criterion nobody evaluated is the exact way a
        # regression suite stops meaning anything.
        bad = failed + no_data
        verdict = "PASS" if bad == 0 else f"FAIL ({failed} failed, {no_data} never ran)"
        print(f"[gate] {verdict}")

        if self.report_path:
            doc = {
                "plan": self.plan.name,
                "verdict": "pass" if bad == 0 else "fail",
                "first_failure": self.first,
                "phases": [
                    {"name": ph.name, "settle": ph.settle, "hold": ph.hold,
                     "gates": {n: {k: v for k, v in rec.items() if k != "summary"}
                               for n, rec in self.acc[ph.name].items()}}
                    for ph in self.plan.phases
                ],
            }
            path = Path(self.report_path)
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(json.dumps(doc, indent=2))
            print(f"[gate] wrote {path}")
        if self.trace is not None:
            self.trace.close()
            print(f"[gate] wrote {self.trace.name}")
        return 1 if bad else 0


def _wrap180(deg: float) -> float:
    """Signed angle difference in (-180, 180]."""
    return (deg + 180.0) % 360.0 - 180.0


# The command the bridge runs over the second gcs link, and the line it logs.
# crash_report changes nothing, and a SIL boot has no crash record, so this is
# its answer. Sent once the FC has booted.
TELEM_CMD_T = 3.0
TELEM_CMD_REPLY = "No crash recorded since power-on"


class _FcTelemetry:
    """The newest of each telemetry message the FC sent, and their bytes on the wire."""

    def __init__(self):
        self.latest = {}
        self.bytes = collections.Counter()
        self.first_t = None
        self.last_t = None

    def rx(self, sim_t, msg_id, payload):
        msg = decode_telemetry(msg_id, payload)
        self.latest[msg_id] = msg
        self.bytes[msg_id] += FRAME_OVERHEAD + len(payload)
        if self.first_t is None:
            self.first_t = sim_t
        self.last_t = sim_t
        return msg

    attitude = property(lambda self: self.latest.get(MSG_ATTITUDE))
    position = property(lambda self: self.latest.get(MSG_POSITION))
    gps = property(lambda self: self.latest.get(MSG_GPS_FIX))
    baro = property(lambda self: self.latest.get(MSG_BARO))
    origin = property(lambda self: self.latest.get(MSG_ORIGIN))
    status = property(lambda self: self.latest.get(MSG_STATUS))
    power = property(lambda self: self.latest.get(MSG_POWER))
    health = property(lambda self: self.latest.get(MSG_HEALTH))

    def summary(self):
        parts = ["[FC]"]
        if (att := self.attitude) is not None:
            parts.append(f"euler(deg)={att.euler[0]:+6.1f} {att.euler[1]:+6.1f} {att.euler[2]:+6.1f} "
                         f"sp={att.setpoint_euler[0]:+6.1f} {att.setpoint_euler[1]:+6.1f} "
                         f"{att.setpoint_euler[2]:+6.1f}")
        if (st := self.status) is not None:
            parts.append(f"armed={st.armed} rc={'up' if st.rc_link_up else 'DOWN'}")
        if (b := self.baro) is not None:
            parts.append(f"baro={b.pressure_pa:.1f}Pa")
        if (g := self.gps) is not None:
            parts.append(f"gps={g.lat:.5f},{g.lon:.5f}/{g.sats}sat")
        if (h := self.health) is not None:
            parts.append(f"imu#={h.imu_count} baro#={h.baro_count} gps#={h.gps_count}")
        return " ".join(parts)

    def report(self):
        """Bytes/s per message over the run, in FC (virtual) time."""
        span = (self.last_t or 0.0) - (self.first_t or 0.0)
        if span <= 0.0:
            return
        rates = {TLM_MSGS[i].DESCRIPTOR.name: n / span for i, n in sorted(self.bytes.items())}
        print(f"[checks] telemetry    {sum(rates.values()):.0f} B/s: "
              + ", ".join(f"{k} {v:.0f}" for k, v in rates.items()))


class _TelemLink:
    """The FC's second gcs link (--telem-port) against its first.

    The gcs sends every byte on every link, so the log records here must be the
    sim link's, in the same order. Other frames are skipped. One shell
    command goes in this way, and its reply has to come out on both links,
    because the FC decodes a command the same whichever link brought it.
    """

    def __init__(self, ser):
        self.ser = ser
        self.parser = FrameParser()
        self.lines = []
        self.link_lines = []
        self.cmd_sent = False

    def poll(self, sim_t):
        # Drained every tick: the terminal behind it sends on Renode's thread, and
        # a socket left full would stall the emulation.
        data = b""
        while chunk := self.ser.read(4096):
            data += chunk
        if data:
            self.lines += [format_log(decode_log(payload))
                           for msg_id, payload in self.parser.feed(data) if msg_id == MSG_LOG]
        if not self.cmd_sent and sim_t > TELEM_CMD_T:
            cmd = flapjack_pb2.Command()
            cmd.crash_report.SetInParent()
            self.ser.write(frame(MSG_SHELL_CMD, cmd.SerializeToString()))
            print("[bridge] sent crash_report over the telemetry link")
            self.cmd_sent = True

    def link_text(self, line):
        """A log line the sim link (--port) carried."""
        self.link_lines.append(line)

    def report(self):
        fails = []
        n = min(len(self.lines), len(self.link_lines))
        first_diff = next((i for i in range(n) if self.lines[i] != self.link_lines[i]), None)
        if not self.lines:
            fails.append("telem link: no log lines at all")
        elif first_diff is not None:
            fails.append(f"telem link: log line {first_diff} differs from the sim link's: "
                         f"{self.lines[first_diff]!r} vs {self.link_lines[first_diff]!r}")
        elif abs(len(self.lines) - len(self.link_lines)) > 1:
            fails.append(f"telem link: {len(self.lines)} log lines against the sim link's "
                         f"{len(self.link_lines)}")
        replies = (sum(TELEM_CMD_REPLY in l for l in self.lines),
                   sum(TELEM_CMD_REPLY in l for l in self.link_lines))
        if self.cmd_sent and min(replies) == 0:
            fails.append(f"telem link: crash_report sent over it, answered {replies[0]}x there "
                         f"and {replies[1]}x on the sim link")
        print(f"[checks] telem link   {len(self.lines)} log lines ({len(self.link_lines)} on the "
              f"sim link); crash_report over it answered {replies[0]}x there, "
              f"{replies[1]}x on the sim link")
        return fails


class _Checks:
    """Physics-level invariants, gathered as the run goes.

    Deliberately not a golden trajectory. The
    then-current *rate* loop settled at an unrepeatable attitude, so asserting on
    it produced false regressions. The loop holds an angle now and the reasoning
    has not been re-derived for it - so these stay what is true of any correct
    flight, and they are the class of fault the SIL has actually caught (motors
    pinned at 1.000, servo commands 20x out of range).
    """

    def __init__(self, nominal_rate_hz=0.0, lockstep=False):
        # Nominal tick rate, for the CONTROL_RATE_FLOOR check. 0 disables it.
        self.nominal_rate_hz = nominal_rate_hz
        # Whose fault a CONTROL_RATE_FLOOR miss is: lock-step measures the rate
        # in Renode's own time, where the host's speed cannot reach it.
        self.lockstep = lockstep
        self.nan = 0
        self.telem = None  # a _TelemLink, on a board with a second gcs link
        self.fc = None     # the _FcTelemetry, for its bandwidth line
        self.parser = None # the sim link's FrameParser, for its corrupt bytes
        self.motor_min, self.motor_max = 1e9, -1e9
        self.servo_min, self.servo_max = 1e9, -1e9
        self.alt_min, self.alt_max = 1e9, -1e9
        self.motor_pinned = 0
        # Battery monitor: pushed changes and the FC's log of them, as (sim_t, kind).
        self.power_pushes = 0
        self.battery_pushed = False
        self.battery_up_t = None
        self.fault_pushed = False
        self.power_events = []
        self.fc_power_events = []
        self.armed_prev = False
        self.armed_without_battery = []
        self.disarmed_at = None
        # Status LEDs: the recording to check, and when Nav first used a GPS position.
        self.led_log = None
        self.nav_pos_t = None
        # Mean |change| per actuator frame while airborne: how hard the loop
        # works the actuators, which is what gyro noise costs. Report-only.
        self.motor_prev = self.servo_prev = None
        self.motor_act = self.servo_act = 0.0
        self.motor_act_n = self.servo_act_n = 0
        # Latest h-agl, from state(). None until the first tick, which counts as
        # on the gear.
        self.alt_agl_ft = None
        self.samples = 0
        # Truth attitude while ARMED, in degrees. The window holds the tail of the
        # run so report() can measure whether it ever stopped moving.
        # Actuator frames, for deriving the CONTROL loop's real rate. It runs
        # once per IMU sample (control.c) rather than once per
        # guidance setpoint, so "is it keeping up" is a question worth answering
        # from the wire instead of assuming the configured period.
        self.motor_frames = 0
        self.t_first = None
        self.t_last = None
        self.att_peak = [0.0, 0.0]
        self.att_window = collections.deque()

        # --- sensor loopback (Firmware/CLAUDE.md, "The sensor loopback") ----
        # Recent pressures as actually pushed, rounded to float32.
        #
        # This used to be a BIT-EXACT comparison, and can no longer be: the
        # value now goes into an emulated BMP390 as a 24-bit ADC count and comes
        # back through the driver's float32 compensation polynomial. What is
        # left is still a strong check - BARO_PA_EPS is ~30x the measured
        # round-trip error, and a decode fault (a mis-scaled coefficient, a
        # swapped byte, a stale slot) is out by kilopascals, not millipascals.
        self.baro_sent = collections.deque(maxlen=64)
        self.baro_frames = 0
        self.baro_echoed = 0
        self.baro_miss = 0

        # GPS cannot use the bit-exact comparison above: NAV-PVT quantises the
        # coordinate to 1e-7 deg, so what comes back is what the wire could
        # represent, not what the FDM held. These are the post-quantisation
        # values, compared within GPS_COORD_EPS.
        self.gps_sent = collections.deque(maxlen=32)
        self.gps_fixes = 0
        self.gps_echoed = 0
        self.gps_miss = 0
        # Set once --gps-stop cuts the wire. After that the FC is expected to
        # report the fix lost exactly once (sats -> 0), which is a correct
        # report rather than a decode mismatch - but only after the cut. The
        # same value arriving while NAV-PVT is still streaming IS a fault.
        self.gps_stopped = False
        self.gps_lost_reports = 0
        # Ticks on which the FDM handed back a non-finite position, so GPS could
        # not be encoded. Non-zero means the flight model diverged; it is
        # reported as its own line rather than folded into the NaN count, which
        # counts FC-side NaN.
        self.gps_nonfinite = 0
        self.imu_nonfinite = 0
        # Frames with NAV_VALID_POSITION set but no origin in them, i.e. an FC
        # that never filled nav_origin_*: the position gate cannot run on those.
        self.nav_pos_no_origin = 0
        self.nav_pos_prev = []

        # --- estimator gates (see the nav_* comment in sim.proto) ------------
        # The opposite of the loopback above: nothing here was sent to the FC,
        # so these compare the FC's own estimate against the FDM's truth.
        #
        # Truth for altitude is height above the point where the FC took its
        # pressure datum, NOT h-agl - the datum is whatever the baro averaged in
        # the first second of firmware boot. So the reference is captured at the
        # exact frame NAV_VALID_BARO_ALT first appears, which is by construction
        # the moment the datum exists. The FDM is frozen at its IC until the FC
        # arms, so that capture is not a race.
        self.nav_alt_datum_m = None
        self.nav_alt_samples = 0
        self.nav_alt_err_max = 0.0
        self.nav_vz_err_max = 0.0

        # Same idea horizontally: the origin is the FC's first usable fix.
        self.nav_origin = None       # (lat_deg, lon_deg)
        self.nav_pos_samples = 0
        self.nav_pos_err_max = 0.0
        self.nav_vel_samples = 0
        self.nav_vel_err_max = 0.0

        self.nav_valid_seen = 0      # union of every bitmask observed

        # Attitude frames, airborne, whose mixer_sat says the mixer scaled an
        # axis back since the previous one (MIXER_SAT_* in mixer.h).
        self.sat_frames = 0
        self.sat_frames_n = 0

    def motors(self, values):
        self.motor_frames += 1
        for v in values:
            if v != v:
                self.nan += 1
                continue
            self.motor_min = min(self.motor_min, v)
            self.motor_max = max(self.motor_max, v)
            # Airborne only, as for attitude (ATTITUDE_AIRBORNE_FT). A climb
            # demanded from the gear pins both motors for ~20 ms while the
            # vehicle settles into it, and full thrust there costs no control
            # authority. Acceptance's liftoff did exactly that, every run.
            airborne = (self.alt_agl_ft is not None
                        and self.alt_agl_ft >= ATTITUDE_AIRBORNE_FT)
            if v >= 0.999 and airborne:
                self.motor_pinned += 1
        self.motor_prev, self.motor_act, self.motor_act_n = self._activity(
            values, self.motor_prev, self.motor_act, self.motor_act_n)

    def servos(self, values):
        for v in values:
            if v != v:
                self.nan += 1
                continue
            self.servo_min = min(self.servo_min, v)
            self.servo_max = max(self.servo_max, v)
        self.servo_prev, self.servo_act, self.servo_act_n = self._activity(
            values, self.servo_prev, self.servo_act, self.servo_act_n)

    def _activity(self, values, prev, total, n):
        airborne = self.alt_agl_ft is not None and self.alt_agl_ft >= ATTITUDE_AIRBORNE_FT
        values = list(values)
        if airborne and prev is not None and all(v == v for v in values):
            total += sum(abs(a - b) for a, b in zip(values, prev)) / len(values)
            n += 1
        return (values if airborne else None), total, n

    def power_tx(self, sim_t, bus_v, fault):
        self.power_pushes += 1
        present = bus_v > BATTERY_PRESENT_V
        if present != self.battery_pushed:
            self.power_events.append((sim_t, "battery connected" if present else "battery gone"))
            self.battery_pushed = present
            self.battery_up_t = sim_t if present else None
        if fault != self.fault_pushed:
            self.power_events.append((sim_t, "ext5v overloaded" if fault else "ext5v recovered"))
            self.fault_pushed = fault

    def fc_log(self, sim_t, text):
        for line in text.splitlines():
            for needle, kind in POWER_LOG_TEXT.items():
                if needle in line:
                    self.fc_power_events.append((sim_t, kind))

    def nav_pos_rx(self, sim_t, nav_valid):
        if self.nav_pos_t is None and (nav_valid & NAV_VALID_POSITION):
            self.nav_pos_t = sim_t

    def _led_fails(self):
        """The recorded LEDs (Scripts/renode/LedRecorder.cs) against the state the
        bridge saw: arming, Nav's GPS position, and the +5V_EXT faults it pushed.
        Times are Renode's virtual seconds, which lock-step keeps equal to sim_t."""
        try:
            lines = Path(self.led_log).read_text().splitlines()
        except OSError:
            return [f"LEDs: no recording at {self.led_log} (Scripts/renode/LedRecorder.cs)"]
        changes = {"green": [], "blue": [], "red": []}
        for line in lines:
            t, name, level = line.split(",")
            changes[name].append((float(t), level == "1"))
        if not any(changes.values()):
            return [f"LEDs: {self.led_log} is empty - the LEDs never changed, or were not recorded"]

        def level_at(name, t):
            on = False
            for tt, v in changes[name]:
                if tt > t:
                    break
                on = v
            return on

        def toggles(name, a, b):
            return [tt for tt, _ in changes[name] if a < tt <= b]

        def longest_hold(name, a, b):
            ts = [a] + toggles(name, a, b) + [b]
            return max(y - x for x, y in zip(ts, ts[1:]))

        def steady(name, a, b, on):
            return not toggles(name, a, b) and level_at(name, a) == on

        fails = []
        if self.t_first is None:
            return fails
        arm, end = self.t_first, self.t_last

        a, b = 2.0, arm - LED_SETTLE_S
        if b - a > 2 * LED_GREEN_DISARMED_MAX_HOLD_S and longest_hold("green", a, b) > LED_GREEN_DISARMED_MAX_HOLD_S:
            fails.append(f"LEDs: green held one level {longest_hold('green', a, b):.2f} s before "
                         f"arming; disarmed it blinks at 1 or 4 Hz")
        if not steady("green", arm + LED_SETTLE_S, end, True):
            fails.append("LEDs: green not solid on while armed")

        if self.nav_pos_t is not None and self.nav_pos_t + LED_SETTLE_S < end:
            if not steady("blue", self.nav_pos_t + LED_SETTLE_S, end, True):
                fails.append("LEDs: blue not solid on once Nav used a GPS position")

        faults, on_t = [], None
        for t, kind in self.power_events:
            if kind == "ext5v overloaded":
                on_t = t
            elif kind == "ext5v recovered" and on_t is not None:
                faults.append((on_t, t))
                on_t = None
        if on_t is not None:
            faults.append((on_t, end))
        # Off while armed and healthy: everywhere from the grace period on,
        # except each fault and the settle after it.
        cursor = arm + LED_RED_ARMED_GRACE_S
        for f_on, f_off in faults + [(end, end)]:
            if f_on > cursor and not steady("red", cursor, f_on, False):
                fails.append(f"LEDs: red not off while armed and healthy, {cursor:.1f}-{f_on:.1f} s")
            cursor = max(cursor, f_off + LED_SETTLE_S)
        for f_on, f_off in faults:
            if f_off - f_on >= LED_FAULT_MIN_S:
                hold = longest_hold("red", f_on + LED_SETTLE_S, f_off)
                if hold > LED_RED_FAULT_MAX_HOLD_S:
                    fails.append(f"LEDs: red did not blink at 2 Hz through the +5V_EXT fault at "
                                 f"{f_on:.1f}-{f_off:.1f} s (held {hold:.2f} s)")
        return fails

    def _power_fails(self):
        """Each pushed change must be logged by the FC in time, and the FC must
        log nothing that was not pushed."""
        fails = []
        unmatched = list(self.fc_power_events)
        for t, kind in self.power_events:
            hit = next((e for e in unmatched if e[1] == kind and t <= e[0] <= t + POWER_LOG_DEADLINE_S[kind]), None)
            if hit is None:
                fails.append(f"battery monitor: pushed '{kind}' at t={t:.2f}s, FC did not log it "
                             f"within {POWER_LOG_DEADLINE_S[kind]:.1f} s")
            else:
                unmatched.remove(hit)
        for t, kind in unmatched:
            fails.append(f"battery monitor: FC logged '{kind}' at t={t:.2f}s, which was never pushed")
        for t in self.armed_without_battery:
            fails.append(f"FC armed at t={t:.2f}s without a battery it could have seen "
                         f"(Mission_ArmBlocker 'no battery')")
        return fails

    def baro_tx(self, pressure_pa):
        """Record a pushed pressure as float32, the way the push carries it."""
        self.baro_frames += 1
        self.baro_sent.append(as_f32(pressure_pa))

    def baro_rx(self, baro):
        """Check one Baro (a new sample, each one) against what was actually sent."""
        self.baro_echoed += 1
        if not any(abs(baro.pressure_pa - sent) <= BARO_PA_EPS for sent in self.baro_sent):
            self.baro_miss += 1

    def gps_tx(self, lat, lon, sats):
        """Record a fix as the wire will actually carry it."""
        self.gps_fixes += 1
        self.gps_sent.append((ubx.coord_on_wire(lat),
                              ubx.coord_on_wire(lon),
                              sats))

    def gps_rx(self, fix):
        """Check one GpsFix (a new publish, each one) against what was sent."""
        self.gps_echoed += 1

        # A fix-loss report: the FC republishes the last known position with the
        # quality fields cleared once the fix goes stale. Expected after the wire
        # is cut, and a fault before it - sats never legitimately reaches 0 while
        # frames carrying a fix are still arriving.
        if fix.sats == 0:
            if self.gps_stopped:
                self.gps_lost_reports += 1
            else:
                self.gps_miss += 1
            return

        for lat, lon, sats in self.gps_sent:
            if (abs(fix.lat - lat) < GPS_COORD_EPS
                    and abs(fix.lon - lon) < GPS_COORD_EPS
                    and fix.sats == sats):
                return
        self.gps_miss += 1

    def sat_rx(self, attitude):
        if self.alt_agl_ft is not None and self.alt_agl_ft >= ATTITUDE_AIRBORNE_FT:
            self.sat_frames_n += 1
            self.sat_frames += attitude.mixer_sat != 0

    def nav_rx(self, fc, fdm):
        """Compare the FC's position/velocity estimate (a new Position) against
        the FDM, with the newest Status, Origin and GpsFix beside it."""
        pos, status = fc.position, fc.status
        if fdm is None or status is None:
            return

        valid = status.nav_valid
        self.nav_valid_seen |= valid

        # NED, down positive - altitude is the negated third element. Reading it
        # the other way round is exactly the sign fault this gate exists to
        # catch, so it is spelled out rather than folded into the comparison.
        est_alt = -pos.pos_ned[2]
        est_vz = -pos.vel_ned[2]

        if valid & NAV_VALID_BARO_ALT:
            h_sl = fdm["position/h-sl-meters"]
            if self.nav_alt_datum_m is None:
                self.nav_alt_datum_m = h_sl
            true_alt = h_sl - self.nav_alt_datum_m
            # h-dot is the FDM's climb rate, positive up, in ft/s.
            true_vz = fdm["velocities/h-dot-fps"] * FT2M

            self.nav_alt_samples += 1
            self.nav_alt_err_max = max(self.nav_alt_err_max, abs(est_alt - true_alt))
            self.nav_vz_err_max = max(self.nav_vz_err_max, abs(est_vz - true_vz))

        if (valid & NAV_VALID_POSITION) and fc.gps is not None and fc.gps.sats:
            # Against the FDM's TRUTH channels, not against the FC's echoed fix.
            #
            # It used to be the latter, and the comment here used to say this
            # gate tested "did the FC apply the flat-earth projection to the
            # right fields, with the right signs, at the right scale". That was
            # only ever meaningful while nav_pos_ned was a PASSTHROUGH of the
            # projected fix. It is an estimate now - HorizontalFilter fuses the
            # fix with integrated accel - so comparing it against the raw fix
            # measures the receiver noise the filter exists to remove, and
            # reported a steady 5-6 m on a vehicle tracking truth. That is the
            # 6-9 m this comment used to warn about, arriving from the other
            # direction.
            #
            # Truth costs nothing here: SensorGps.xml publishes lat_true_rad
            # beside lat_rad precisely so the corrupted value can be sent and
            # the estimate asserted against the clean one.
            #
            # Projected from the FC's OWN origin, as Origin reports it, so
            # this is the FC's absolute position against truth. It used to be
            # differential against the first nav sample, but that sample is the
            # first raw fix adopted as-is, so its receiver noise became a
            # standing offset: the estimate converged on truth and the gate read
            # the first fix's error. The origin cannot be recovered from the
            # echoed fixes either, because nav adopts whichever fix it happens
            # to consume first. Same projection and radius as Nav_UpdateGps.
            #
            # Armed samples only. Nav adopts its first fix as-is, receiver noise
            # and all (3.9 m on the fixed JSBSim seed), and the filter pulls it
            # onto truth over the ~3 s before arming: 3.9 m at the first sample,
            # 1.0 m at arming, 1.1 m worst once armed. Counting the pre-arm
            # samples gated on one noise draw, not on the estimate.
            lat_true = fdm[PROP_GPS_LAT_TRUE] * RAD2DEG
            lon_true = fdm[PROP_GPS_LON_TRUE] * RAD2DEG
            lat0, lon0 = (fc.origin.lat, fc.origin.lon) if fc.origin is not None else (0.0, 0.0)
            if lat0 == 0.0 and lon0 == 0.0:
                self.nav_pos_no_origin += 1
            elif status.armed and math.isfinite(lat_true) and math.isfinite(lon_true):
                expect_dn = math.radians(lat_true - lat0) * 6371000.0
                expect_de = (math.radians(lon_true - lon0) * 6371000.0
                             * math.cos(math.radians(lat0)))

                self.nav_pos_samples += 1
                self.nav_pos_err_max = max(
                    self.nav_pos_err_max,
                    math.hypot(pos.pos_ned[0] - expect_dn,
                               pos.pos_ned[1] - expect_de))

        # Horizontal velocity, which only became an estimate worth gating when
        # the same filter started producing it. Truth again, and no differential
        # trick needed - velocity has no origin to cancel.
        if valid & NAV_VALID_VELOCITY:
            vn_true = fdm[PROP_GPS_VN_TRUE]
            ve_true = fdm[PROP_GPS_VE_TRUE]
            if math.isfinite(vn_true) and math.isfinite(ve_true):
                self.nav_vel_samples += 1
                self.nav_vel_err_max = max(
                    self.nav_vel_err_max,
                    math.hypot(pos.vel_ned[0] - vn_true,
                               pos.vel_ned[1] - ve_true))

    def state(self, alt, euler, armed=False, sim_t=0.0):
        if armed and not self.armed_prev and self.power_pushes:
            if self.battery_up_t is None or sim_t - self.battery_up_t < BATTERY_SEEN_S:
                self.armed_without_battery.append(sim_t)
        self.armed_prev = armed
        self.samples += 1
        self.alt_agl_ft = alt
        # Control only writes outputs while armed (Control_Task), so the rate
        # window opens at arming. Timing from tick 0 charged the boot and the
        # attitude settle to the loop: a lock-stepped hover at exactly 400 Hz read
        # 339 Hz, because lock-step counts the boot the bridge used to start after.
        if armed:
            if self.t_first is None:
                self.t_first = sim_t
            self.t_last = sim_t
        if alt != alt or any(e != e for e in euler):
            self.nan += 1
            return
        self.alt_min = min(self.alt_min, alt)
        self.alt_max = max(self.alt_max, alt)

        # Disarmed, or still on the gear, the attitude says nothing about the
        # loop - see ATTITUDE_AIRBORNE_FT. A plan that never flies simply
        # produces no window, and report() then has nothing to assert.
        if not armed or alt < ATTITUDE_AIRBORNE_FT:
            return
        roll, pitch = math.degrees(euler[0]), math.degrees(euler[1])
        self.att_peak[0] = max(self.att_peak[0], abs(roll))
        self.att_peak[1] = max(self.att_peak[1], abs(pitch))
        self.att_window.append((sim_t, roll, pitch))
        while self.att_window and (sim_t - self.att_window[0][0]) > ATTITUDE_SETTLE_S:
            self.att_window.popleft()

    def _settle_pkpk(self):
        """Peak-to-peak roll and pitch over the tail of the run, or None."""
        if len(self.att_window) < 2:
            return None
        rolls = [w[1] for w in self.att_window]
        pitches = [w[2] for w in self.att_window]
        return (max(rolls) - min(rolls), max(pitches) - min(pitches))

    def report(self, armed_ever: bool) -> int:
        """Print a pass/fail summary; return a process exit code."""
        fails = []
        if not armed_ever:
            fails.append("FC never armed")
        if self.nan:
            fails.append(f"{self.nan} NaN samples")
        if self.gps_nonfinite:
            fails.append(f"FDM position went non-finite on {self.gps_nonfinite} ticks "
                         f"- the flight model diverged")
        if self.motor_pinned:
            fails.append(f"motor saturated at 1.000 on {self.motor_pinned} samples")
        if self.motor_max > 1.0 or self.motor_min < 0.0:
            fails.append(f"motor out of [0,1]: {self.motor_min:.3f}..{self.motor_max:.3f}")
        if max(abs(self.servo_min), abs(self.servo_max)) > 1.5708:
            fails.append(f"servo outside +/-pi/2: {self.servo_min:.3f}..{self.servo_max:.3f}")

        # Sensor loopback. Silent if the sensor was never streamed this run, so
        # a --dry-run or a plan that predates baro support still passes.
        if self.baro_frames:
            if self.baro_echoed == 0:
                fails.append(f"baro: {self.baro_frames} samples pushed, FC read none "
                             f"(check Baro_Task, the BMP390 model and the SPI5 mux)")
            elif self.baro_miss:
                fails.append(f"baro loopback mismatch on {self.baro_miss}/{self.baro_echoed} "
                             f"echoes - the FC reported a pressure that was never sent")
        if self.gps_fixes:
            if self.gps_echoed == 0:
                fails.append(f"gps: {self.gps_fixes} fixes sent, FC decoded none "
                             f"(check Gps_Task / the UBX wire on USART2)")
            elif self.gps_miss:
                fails.append(f"gps loopback mismatch on {self.gps_miss}/{self.gps_echoed} "
                             f"echoes - the FC reported a fix that was never sent")
            # --gps-stop asserts the failsafe: the FC must announce the loss, not
            # leave a stale fix sitting in every subscriber's cache looking live.
            if self.gps_stopped and self.gps_lost_reports == 0:
                fails.append("gps: NAV-PVT was cut but the FC never reported the fix lost "
                             "(check GPS_FIX_TIMEOUT_US / Gps_HasFix)")

        if self.disarmed_at is not None:
            fails.append(f"FC disarmed at t={self.disarmed_at:.2f}s, during the plan")
        fails += self._power_fails()
        if self.led_log is not None:
            fails += self._led_fails()

        # Attitude gates - see ATTITUDE_MAX_DEG / ATTITUDE_SETTLE_PKPK_DEG.
        if self.att_peak[0] > ATTITUDE_MAX_DEG or self.att_peak[1] > ATTITUDE_MAX_DEG:
            fails.append(f"attitude departed: peak roll {self.att_peak[0]:.1f} deg, "
                         f"pitch {self.att_peak[1]:.1f} deg (limit {ATTITUDE_MAX_DEG:.0f})")
        pkpk = self._settle_pkpk()
        if pkpk is not None and max(pkpk) > ATTITUDE_SETTLE_PKPK_DEG:
            fails.append(f"attitude never settled: last {ATTITUDE_SETTLE_S:.0f}s peak-to-peak "
                         f"roll {pkpk[0]:.1f} deg, pitch {pkpk[1]:.1f} deg "
                         f"(limit {ATTITUDE_SETTLE_PKPK_DEG:.1f})")

        # Estimator gates. Each is silent unless its INPUT was actually streamed,
        # so a --dry-run or an older plan still passes - but once the sensor was
        # fed, "the estimator never produced anything" is a failure rather than a
        # quiet skip. That distinction is the whole point: asserting against a
        # field nobody populated is how a green gate comes to mean nothing.
        if self.baro_frames:
            if not (self.nav_valid_seen & NAV_VALID_BARO_ALT):
                fails.append("nav: baro streamed but NAV_VALID_BARO_ALT never set - "
                             "the altitude estimate never came up (check the datum "
                             "warmup in Nav_UpdateBaro)")
            elif self.nav_alt_err_max > NAV_ALT_EPS_M:
                fails.append(f"nav altitude off by {self.nav_alt_err_max:.2f} m "
                             f"(limit {NAV_ALT_EPS_M:.1f}) - check the sign of "
                             f"Nav_VerticalAccelUp and the pos_ned[2] negation")
            elif self.nav_vz_err_max > NAV_VZ_EPS_MPS:
                fails.append(f"nav climb rate off by {self.nav_vz_err_max:.2f} m/s "
                             f"(limit {NAV_VZ_EPS_MPS:.1f})")
        if self.gps_fixes and not self.gps_stopped:
            if not (self.nav_valid_seen & NAV_VALID_POSITION):
                fails.append("nav: GPS streamed but NAV_VALID_POSITION never set - "
                             "the fix reached the topic but not the estimate")
            elif self.nav_pos_no_origin:
                fails.append(f"nav: {self.nav_pos_no_origin} frames had a valid position "
                             f"but no nav_origin, so position could not be checked")
            elif self.nav_pos_err_max > NAV_POS_EPS_M:
                fails.append(f"nav horizontal position off truth by "
                             f"{self.nav_pos_err_max:.2f} m (limit {NAV_POS_EPS_M:.1f})")
            if self.nav_vel_samples and self.nav_vel_err_max > NAV_VEL_EPS_MPS:
                fails.append(f"nav horizontal velocity off truth by "
                             f"{self.nav_vel_err_max:.2f} m/s (limit {NAV_VEL_EPS_MPS:.1f})")

        print()
        print("[checks] ---------------------------------------------")
        print(f"[checks] samples      {self.samples}")
        print(f"[checks] motor range  {self.motor_min:.3f} .. {self.motor_max:.3f}")
        print(f"[checks] servo range  {self.servo_min:+.3f} .. {self.servo_max:+.3f} rad")
        print(f"[checks] altitude     {self.alt_min:.1f} .. {self.alt_max:.1f} ft")
        if self.servo_act_n and self.motor_act_n:
            print(f"[checks] activity     servo {1000.0 * self.servo_act / self.servo_act_n:.3f} mrad/frame, "
                  f"motor {1000.0 * self.motor_act / self.motor_act_n:.3f} e-3/frame (airborne mean |delta|)")
        if self.sat_frames_n:
            print(f"[checks] saturation   {self.sat_frames} of {self.sat_frames_n} airborne Attitude frames")
        if self.baro_frames:
            print(f"[checks] baro         {self.baro_frames} sent, {self.baro_echoed} echoed, "
                  f"{self.baro_miss} mismatched")
        if self.gps_fixes:
            lost = f", {self.gps_lost_reports} fix-loss report(s)" if self.gps_stopped else ""
            print(f"[checks] gps          {self.gps_fixes} sent, {self.gps_echoed} echoed, "
                  f"{self.gps_miss} mismatched{lost}")
        if self.nav_alt_samples:
            print(f"[checks] nav alt      {self.nav_alt_samples} samples, "
                  f"max err {self.nav_alt_err_max:.2f} m, "
                  f"vz max err {self.nav_vz_err_max:.2f} m/s")
        if self.nav_pos_samples:
            print(f"[checks] nav pos      {self.nav_pos_samples} samples, "
                  f"max err {self.nav_pos_err_max:.2f} m")
        if self.nav_vel_samples:
            print(f"[checks] nav vel      {self.nav_vel_samples} samples, "
                  f"max err {self.nav_vel_err_max:.2f} m/s")
        if self.baro_frames or self.gps_fixes:
            print(f"[checks] nav valid    0x{self.nav_valid_seen:02x} "
                  f"(attitude={bool(self.nav_valid_seen & NAV_VALID_ATTITUDE)} "
                  f"baro_alt={bool(self.nav_valid_seen & NAV_VALID_BARO_ALT)} "
                  f"position={bool(self.nav_valid_seen & NAV_VALID_POSITION)} "
                  f"velocity={bool(self.nav_valid_seen & NAV_VALID_VELOCITY)})")
        if self.motor_frames and self.t_first is not None and self.t_last > self.t_first:
            achieved = self.motor_frames / (self.t_last - self.t_first)
            print(f"[checks] control     {self.motor_frames} actuator frames over "
                  f"{self.t_last - self.t_first:.1f}s sim = "
                  f"{achieved:.0f} Hz")
            floor = CONTROL_RATE_FLOOR * self.nominal_rate_hz
            if self.nominal_rate_hz and achieved < floor and self.lockstep:
                fails.append(
                    f"control loop ran at {achieved:.0f} Hz of virtual time against "
                    f"{self.nominal_rate_hz:.0f} nominal ({achieved / self.nominal_rate_hz:.0%}, "
                    f"floor {CONTROL_RATE_FLOOR:.0%}). Lock-step takes the host out of "
                    f"this, so the firmware is missing its rate on a 64 MIPS core")
            elif self.nominal_rate_hz and achieved < floor:
                # Deliberately worded as "measured nothing", not as a firmware
                # fault: every other FAIL here is a claim about the build, and
                # this one is a claim about the host it ran on.
                fails.append(
                    f"rig underdelivered - {achieved:.0f} Hz achieved against "
                    f"{self.nominal_rate_hz:.0f} nominal ({achieved / self.nominal_rate_hz:.0%}, "
                    f"floor {CONTROL_RATE_FLOOR:.0%}). This run measured nothing; "
                    f"free up the host and repeat rather than reading the gates below")
        pkpk = self._settle_pkpk()
        if pkpk is not None:
            print(f"[checks] attitude     peak roll {self.att_peak[0]:.1f} / pitch "
                  f"{self.att_peak[1]:.1f} deg; last {ATTITUDE_SETTLE_S:.0f}s pk-pk "
                  f"{pkpk[0]:.2f} / {pkpk[1]:.2f} deg")
        if self.led_log is not None:
            print(f"[checks] leds         recorded in {self.led_log}")
        if self.power_pushes:
            print(f"[checks] battery      {self.power_pushes} pushes, {len(self.power_events)} "
                  f"change(s), {len(self.fc_power_events)} logged by the FC")
        if self.telem is not None:
            fails += self.telem.report()
        if self.fc is not None:
            self.fc.report()
        # Every byte the FC sends is a frame, so one dropped once in step is a
        # frame corrupted on its way out, which would otherwise just vanish.
        links = [("sim link", self.parser)] + ([("telem link", self.telem.parser)] if self.telem else [])
        links = [(name, p) for name, p in links if p is not None]
        if links:
            print("[checks] frames       " + ", ".join(f"{name} {p.corrupt} corrupt bytes" for name, p in links))
            fails += [f"{name}: {p.corrupt} bytes outside any good frame" for name, p in links if p.corrupt]
        print(f"[checks] NaN samples  {self.nan}")
        if self.gps_nonfinite or self.imu_nonfinite:
            print(f"[checks] FDM diverged {self.gps_nonfinite} non-finite GPS ticks, "
                  f"{self.imu_nonfinite} IMU")
        for f in fails:
            print(f"[checks] FAIL: {f}")
        print("[checks] " + ("PASS" if not fails else f"FAIL ({len(fails)})"))
        return 1 if fails else 0


def main(argv=None):
    ap = argparse.ArgumentParser(prog="board.py sim", description="JSBSim <-> Flapjack HIL bridge")
    ap.add_argument("--port", default=None,
                    help=f"the FC's sim link. Defaults to {sil_url(SIL_LINK_PORT)}, i.e. a "
                         "SIL run against `board.py renode`; give a real device (COM7, "
                         "/dev/ttyUSB0) to drive a board. When this is a socket every "
                         "other wire below defaults to its SIL port too, so a plain "
                         "`board.py sim` wires the whole rig. Pass `none` to any of them "
                         "to leave that wire off.")
    ap.add_argument("--baud", type=int, default=460800)
    ap.add_argument("--board", default="flapjack-v1", choices=sorted(BOARD_SENSORS),
                    help="the board the FC image is for: sets the sensor alignments the "
                         "bridge mounts its samples at, and whether there is a battery "
                         "monitor to push into (default flapjack-v1)")
    ap.add_argument("--rc-port", default=None,
                    help=f"port carrying CRSF frames to the FC's RX UART (USART3). "
                         f"Defaults to {sil_url(SIL_RC_PORT)} on a SIL run. This is the "
                         "only RC path - with `none` the FC gets no sticks and will "
                         "never arm.")
    ap.add_argument("--rc-baud", type=int, default=416666,
                    help="CRSF baud (spec default for dual-wire full duplex); ignored "
                         "for a socket:// URL, and Renode does not pace bytes anyway")
    ap.add_argument("--rc-rate", type=float, default=50.0,
                    help="CRSF frame rate (Hz). A real link runs 50-150; the FC polls "
                         "Rx_Task at 50, so faster only wastes frames.")
    ap.add_argument("--rc-stop", type=float, default=None, metavar="SECONDS",
                    help="stop sending CRSF this many seconds in, imitating a receiver "
                         "dropping into failsafe. The FC should report rc_link_up=False "
                         "about a second later.")
    ap.add_argument("--rate", type=float, default=400.0,
                    help="IMU stream rate (Hz). The emulated BMI323 raises drdy per push, "
                         "so this is the FC's IMU rate and therefore its control-loop rate. "
                         "It is also the lock-step tick. 400, not the 800 Hz ODR "
                         "devices/imu.c programs: at 800 a free-running Renode falls to "
                         "~0.7x real time and the FC sees the FDM sped up ~1.4x; in "
                         "lock-step 800 is correct but takes longer")
    ap.add_argument("--lockstep", action=argparse.BooleanOptionalAction, default=None,
                    help="step Renode one tick at a time over External Control instead of "
                         "streaming against wall-clock, so host speed cannot change what "
                         "the FC sees. On by default when --port is a socket (a SIL run); "
                         "must match `board.py renode`, which is lock-step unless given "
                         "--no-lockstep. Impossible against a real board.")
    ap.add_argument("--ec-port", type=int, default=3345,
                    help="Renode's External Control port (`board.py renode --ec-port`)")
    ap.add_argument("--realtime", action="store_true",
                    help="in lock-step, never run faster than wall-clock. For someone "
                         "watching the GUI or flying its sticks; a scripted plan wants "
                         "the default, which runs as fast as the host allows")
    ap.add_argument("--imu-port", default=None,
                    help=f"port carrying samples to the emulated BMI323. Defaults to "
                         f"{sil_url(SIL_IMU_PORT)} on a SIL run. Under Renode every "
                         "sensor is its real driver talking to an emulated part, so "
                         "this is the only accel/gyro path; with `none` the FC logs "
                         "'IMU stopped producing data' and never gets an attitude.")
    ap.add_argument("--mag-port", default=None,
                    help=f"port carrying field samples to the emulated MMC5983. Defaults "
                         f"to {sil_url(SIL_MAG_PORT)} on a SIL run. Only mag path; with "
                         "`none` the attitude estimate runs 6DOF and the heading is free "
                         "to drift.")
    ap.add_argument("--baro-port", default=None,
                    help=f"port carrying pressure/temperature to the emulated BMP390. "
                         f"Defaults to {sil_url(SIL_BARO_PORT)} on a SIL run. Only baro "
                         "path; with `none` NAV_VALID_BARO_ALT never sets and there is "
                         "no altitude.")
    ap.add_argument("--mag-rate", type=float, default=100.0,
                    help="magnetometer push rate in Hz (default 100, the MMC5983 "
                         "continuous rate mmc5983.c programs). The emulated part raises "
                         "drdy on every push, so this IS the FC's mag interrupt rate - "
                         "pushing faster models a part the board does not have.")
    ap.add_argument("--led-log", default=None, metavar="PATH",
                    help="the CSV `board.py renode --led-log` records the status LEDs to. "
                         "On a board with LEDs (V4) the run checks their patterns against "
                         "arming, Nav's GPS position and any pushed +5V_EXT fault. "
                         "Lock-step only: it compares Renode's virtual time with sim time.")
    ap.add_argument("--power-port", default=None,
                    help=f"port carrying battery samples to the emulated INA226. Defaults "
                         f"to {sil_url(SIL_POWER_PORT)} on a SIL run of a board with a "
                         "battery monitor (V4). Without it the FC sees no battery and "
                         "will not arm.")
    ap.add_argument("--battery-v", type=float, default=12.6,
                    help="battery bus voltage pushed to the INA226 (default 12.6, a "
                         "full 3S)")
    ap.add_argument("--power-rate", type=float, default=50.0,
                    help="INA226 push rate in Hz (default 50). Each push is one "
                         "conversion; the FC polls every 50 ms.")
    ap.add_argument("--baro-rate", type=float, default=50.0,
                    help="barometer push rate (Hz). Its own rate rather than the "
                         "400 Hz sensor stream - a real barometer is a 10-50 Hz part, "
                         "and the emulated one only raises drdy_press when a fresh "
                         "sample lands, so this really does pace Baro_Task. 0 "
                         "disables baro entirely.")
    ap.add_argument("--gps-port", default=None,
                    help=f"port carrying UBX NAV-PVT to the FC's GPS UART (USART2). "
                         f"Defaults to {sil_url(SIL_GPS_PORT)} on a SIL run. Like "
                         "--rc-port this is the only GPS path: the sim link carries no "
                         "GPS frame, so the SIL exercises the real frame assembler and "
                         "NAV-PVT decode.")
    ap.add_argument("--telem-port", default=None,
                    help=f"the FC's second gcs link (USART6, J3). Defaults to "
                         f"{sil_url(SIL_TELEM_PORT)} on a SIL run of a board that has one "
                         "(V4). The run then checks that it carries the sim link's log "
                         "lines and answers a shell command sent over it.")
    ap.add_argument("--gps-baud", type=int, default=38400,
                    help="GPS baud (matches UBLOX_BAUD_RATE); ignored for a socket:// URL")
    ap.add_argument("--gps-stop", type=float, default=None, metavar="SECONDS",
                    help="stop sending NAV-PVT this many seconds in, imitating a dead "
                         "antenna or an unplugged receiver. The FC should report the "
                         "fix lost (sats -> 0) about GPS_FIX_TIMEOUT_US later, rather "
                         "than leaving a stale fix looking current.")
    ap.add_argument("--gps-rate", type=float, default=10.0,
                    help="GPS fix rate (Hz), one NAV-PVT per fix. Default 10, the rate "
                         "drivers/gps/gps.c configures the BN-880 to. 0 disables GPS "
                         "entirely.")
    ap.add_argument("--model", default="tiltrotor", help="JSBSim aircraft model name")
    ap.add_argument("--seed", type=int, default=None,
                    help="JSBSim sensor-noise seed. Lock-stepped runs otherwise "
                         "repeat exactly, so this is the only way to get a spread "
                         "when calibrating a gate")
    ap.add_argument("--root", default=str(Path(__file__).parent / "jsbsim"),
                    help="JSBSim root dir (contains aircraft/, engine/)")
    ap.add_argument("--hover-throttle", type=float, default=0.5)
    ap.add_argument("--plan", default=None,
                    help="flight plan (YAML) to fly once the FC arms, e.g. "
                         "Scripts/sim/plans/yaw_step.yaml. The bridge exits with the "
                         "check summary when the plan finishes.")
    ap.add_argument("--keep-going", action="store_true",
                    help="on a gate violation, carry on flying instead of stopping. "
                         "Off by default: a departed vehicle makes every later phase "
                         "meaningless, and stopping puts the failure at the END of the "
                         "log instead of burying it under the rest of the run.")
    ap.add_argument("--gate-report", default="Build/sil_report.json", metavar="PATH",
                    help="write the per-phase gate results here as JSON, for diffing "
                         "one build against another. Empty string disables.")
    ap.add_argument("--gate-trace", default=None, metavar="PATH",
                    help="write a per-sample commanded-vs-truth CSV for every phase, "
                         "settle windows included. For CALIBRATION: it is what "
                         "separates a settle that is too short from an overshoot, "
                         "which the pass/fail summary cannot do.")
    ap.add_argument("--hold-until-armed", action=argparse.BooleanOptionalAction, default=True,
                    help="freeze the FDM at its initial condition until the FC arms, so "
                         "the model is not integrating ground contact for the ~20 s the "
                         "attitude estimate takes to settle")
    ap.add_argument("--arm-delay", type=float, default=2.0,
                    help="seconds to settle before raising the arm switch (the FC "
                         "holds the request until its own arming gate opens)")
    ap.add_argument("--gui-port", type=int, default=GUI_PORT, metavar="PORT",
                    help="publish sim state (FDM truth + FC telemetry + actuator "
                         f"commands) as JSON over UDP to {GUI_HOST}:PORT at "
                         f"{GUI_RATE:.0f} Hz, for `board.py gui`, and accept that "
                         "GUI's stick overrides in reply; 0 disables")
    ap.add_argument("--dry-run", action="store_true",
                    help="no JSBSim: emit a fixed 20deg-roll attitude to validate the link")
    ap.add_argument("--tumble", type=float, default=0.0, metavar="SECONDS",
                    help="sweep the synthesized attitude through every orientation for "
                         "the first SECONDS of a run, before arming, for a mag "
                         "calibration capture (with --stream MagRaw:25 --capture FILE, "
                         "then `board.py magcal FILE`); the FDM itself stays held, so the "
                         "nav-vs-truth checks see the sweep too and are not meaningful")
    ap.add_argument("--stream", action="append", default=[], metavar="NAME:HZ[:AXIS]",
                    help="once the FC is up, set a telemetry message's rate, e.g. "
                         "RateLoop:100:pitch (the axis is RateLoop's, roll by default) or "
                         "MagRaw:25; 0 turns it off; repeatable")
    ap.add_argument("--capture", metavar="FILE", default=None,
                    help="save every byte the FC sends on the sim link, for `board.py magcal`")
    ap.add_argument("--send-pid", metavar="AXIS:GAIN:VALUE", default=None,
                    help="send one shell set_pid command over the same link, e.g. "
                         "roll:kp:0.5 - exercises logging, sim frames and the shell together")
    ap.add_argument("--pid-delay", type=float, default=3.0,
                    help="seconds to wait before sending --send-pid")
    args = ap.parse_args(argv)
    streams = []
    for spec in args.stream:
        name, hz, axis = (spec.split(":") + ["roll"])[:3]
        if name not in MSG_IDS or not hz.isdigit() or axis not in AXES:
            ap.error(f"--stream {spec}: want NAME:HZ[:AXIS], NAME one of {', '.join(MSG_IDS)}, "
                     f"AXIS one of {', '.join(AXES)}")
        streams.append((name, int(hz), axis))
    select_board(args.board)
    resolve_ports(args)
    if args.lockstep is None:
        args.lockstep = args.port.startswith("socket://")

    flight_plan = planlib.load(args.plan) if args.plan else None
    # A phases plan is a flight test, and --dry-run has no flight model to test
    # against. Refusing up front beats the alternative: every gate reporting
    # NOT RUN forty minutes later, which reads like a firmware failure.
    if flight_plan is not None and flight_plan.phases and args.dry_run:
        raise SystemExit(f"--dry-run cannot fly '{flight_plan.name}': its gates need "
                         f"FDM truth. Use a plain 'plan:' file to exercise the link.")

    pending_pid = None
    if args.send_pid:
        axis_s, gain_s, value_s = args.send_pid.split(":")
        pending_pid = (
            flapjack_pb2.Axis.Value(axis_s.upper()),
            flapjack_pb2.PidGainType.Value(gain_s.upper()),
            float(value_s),
        )

    ser = open_port(args.port, args.baud, timeout=0)
    telem = _TelemLink(open_port(args.telem_port, args.baud, timeout=0)) if args.telem_port else None
    parser = FrameParser()
    # Unbuffered, so whatever way the run ends, the capture holds every byte read.
    capture = open(args.capture, "wb", buffering=0) if args.capture else None
    dt = 1.0 / args.rate

    # CRSF on its own wire drives Rx_Task -> Crsf_ProcessFrame -> Rc_Update, i.e.
    # the path the aircraft actually flies. There is no longer a shortcut past it.
    rc_ser = open_port(args.rc_port, args.rc_baud, timeout=0) if args.rc_port else None
    rc_period = 1.0 / args.rc_rate if args.rc_rate > 0 else 0.0
    next_rc = 0.0

    # Samples are pushed into the emulated parts rather than handed to the FC,
    # so a SIL run exercises the register maps, the SPI framing and the
    # chip-select timing instead of stepping over all three. Mag and baro share
    # SPI5 behind a multiplexer, so this also exercises bus arbitration between
    # two devices on separate chip selects.
    # Each part answers every sample with an ack byte, and those are the only
    # reads on these sockets: lock-step blocks on them, free-run drains them.
    sample_timeout = SAMPLE_ACK_TIMEOUT_S if args.lockstep else 0
    imu_ser = open_port(args.imu_port, args.baud, timeout=sample_timeout) if args.imu_port else None
    mag_ser = open_port(args.mag_port, args.baud, timeout=sample_timeout) if args.mag_port else None
    baro_ser = open_port(args.baro_port, args.baud, timeout=sample_timeout) if args.baro_port else None
    power_ser = open_port(args.power_port, args.baud, timeout=sample_timeout) if args.power_port else None
    acks_due = collections.Counter()
    power_period = 1.0 / args.power_rate if args.power_rate > 0 else 0.0
    next_power = 0.0

    baro_period = 1.0 / args.baro_rate if args.baro_rate > 0 else 0.0
    mag_period = 1.0 / args.mag_rate if args.mag_rate > 0 else 0.0
    next_baro = 0.0
    next_mag = 0.0

    # NAV-PVT on its own wire drives Gps_DataReceivedHandler -> the NAV-PVT
    # decode, i.e. the path a real receiver drives. No sim-link shortcut.
    gps_ser = open_port(args.gps_port, args.gps_baud, timeout=0) if args.gps_port else None
    gps_period = 1.0 / args.gps_rate if args.gps_rate > 0 else 0.0
    next_gps = 0.0

    clock = None
    if args.lockstep:
        try:
            clock = RenodeClock(args.ec_port)
        except OSError as e:
            raise SystemExit(f"lock-step: no Renode External Control server on port "
                             f"{args.ec_port} ({e}). Start Renode with `board.py renode`, "
                             f"or free-run both sides with --no-lockstep.")

    # Simulation time: the FDM advances exactly one dt per tick, so this is an
    # exact clock, and every input is scheduled off it. In lock-step it is also
    # Renode's virtual time to the nanosecond. Wall time only paces the sleep -
    # scheduling off it would let host load move where samples and sticks land.
    tick = 0
    sim_t = 0.0
    arm_sim_t = None          # sim time at which the FC armed; plan t=0
    checks = _Checks(nominal_rate_hz=args.rate, lockstep=args.lockstep)
    checks.telem = telem
    if args.led_log and BOARD_SENSORS[args.board][3]:
        if args.lockstep:
            checks.led_log = args.led_log
        else:
            print("[bridge] LED checks skipped: they need lock-step to line Renode's "
                  "time up with sim time")
    gates = _Gates(flight_plan, keep_going=args.keep_going,
                   report_path=args.gate_report, trace_path=args.gate_trace)

    fdm = None
    if not args.dry_run:
        import jsbsim
        fdm = jsbsim.FGFDMExec(args.root)
        fdm.set_dt(dt)
        if not fdm.load_model(args.model):
            raise SystemExit(f"failed to load JSBSim model '{args.model}' from {args.root}")
        if args.seed is not None:
            fdm["simulation/randomseed"] = args.seed
        # Parked on the gear: CG 0.10 m above the contacts, less the ~7.6 mm the
        # three springs (25 lbf/ft each) sag under 0.85 kg. Held any higher, the
        # vehicle free-falls the gap the moment it arms and idles, and the
        # touchdown spike leaves the nav climb-rate estimate 1.5 m/s off.
        fdm["ic/h-sl-ft"] = 0.30
        fdm.run_ic()

    gui_sock = None
    if args.gui_port:
        gui_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        # Also the receive side, for the GUI's stick overrides. Never blocks:
        # the sim's pace must not depend on a viewer having something to say.
        gui_sock.setblocking(False)
    gui_period = 1.0 / GUI_RATE
    next_gui = 0.0
    fdm_suspended = False
    # Latest FC output, held between publishes: the FC replies asynchronously,
    # so a frame type that did not arrive this tick is stale, not absent.
    last_servo = []
    last_motor = []
    fc = _FcTelemetry()
    checks.fc = fc
    checks.parser = parser
    # Sticks the GUI is flying with, and when they last arrived.
    gui_rc = None
    gui_rc_at = 0.0

    t0 = time.perf_counter()
    next_tick = t0
    armed_sent = False
    hover_sent = False
    fc_armed = False
    last_print = t0

    print(f"[bridge] {'DRY-RUN' if args.dry_run else 'JSBSim'} on {args.port}@{args.baud}, {args.rate:.0f} Hz")
    if clock is not None:
        print(f"[bridge] lock-step with Renode on port {args.ec_port}, "
              f"{'capped at real time' if args.realtime else 'as fast as the host allows'}")
    else:
        print("[bridge] free-running against wall-clock")
    if imu_ser is not None:
        print(f"[bridge] IMU samples on {args.imu_port}, {args.rate:.0f} Hz")
    else:
        print("[bridge] WARNING: no --imu-port, so the emulated BMI323 gets no samples "
              "and the FC never gets an attitude")
    if mag_ser is not None:
        print(f"[bridge] mag samples on {args.mag_port}, {args.mag_rate:.0f} Hz")
    else:
        print("[bridge] WARNING: no --mag-port, so the emulated MMC5983 gets no samples "
              "and the heading is unreferenced")
    if power_ser is not None and power_period:
        print(f"[bridge] battery samples on {args.power_port}, {args.power_rate:.0f} Hz, "
              f"{args.battery_v:.2f} V")
    elif BOARD_SENSORS[args.board][2]:
        print("[bridge] WARNING: no --power-port, so the emulated INA226 sees no battery "
              "and the FC will not arm")
    if baro_ser is not None and baro_period:
        print(f"[bridge] baro samples on {args.baro_port}, {args.baro_rate:.0f} Hz")
    else:
        print("[bridge] WARNING: no --baro-port, so the emulated BMP390 gets no samples "
              "and the FC has no altitude")
    if rc_ser is not None:
        print(f"[bridge] CRSF RC on {args.rc_port}@{args.rc_baud}, {args.rc_rate:.0f} Hz")
    else:
        print("[bridge] WARNING: no --rc-port, so the FC receives no RC and will not arm")
    if gui_sock is not None:
        print(f"[bridge] GUI feed on udp://{GUI_HOST}:{args.gui_port}, {GUI_RATE:.0f} Hz "
              "(replies fly the sticks)")
    while True:
        now = time.perf_counter()

        # Schedules below fire on the tick nearest their due time and advance by
        # whole periods. sim_t is a float multiple of dt, so `sim_t >= sim_t_prev
        # + period` can round a 10 ms period onto every 5th tick instead of every
        # 4th, and the part then runs at 80 Hz instead of 100.
        due_t = sim_t + dt / 2

        # --- read FC -> PC frames, log records included ---
        data = ser.read(256)
        if clock is not None:
            # All of the last step's output is already in the socket when
            # run_for returns, and whatever is left unread would be applied a
            # tick late - so a fixed one-tick actuator delay would become a
            # varying one.
            while more := ser.read(4096):
                data += more
        if data and capture is not None:
            capture.write(data)
        if data:
            for msg_id, payload in parser.feed(data):
                if msg_id == MSG_SERVO:
                    sc = sim_pb2.ServoCmd(); sc.ParseFromString(payload)
                    checks.servos(sc.angle)
                    last_servo = list(sc.angle)
                    if fdm:
                        for i, a in enumerate(sc.angle[:2]):
                            fdm[PROP_TILT[i]] = a
                elif msg_id == MSG_MOTOR:
                    mc = sim_pb2.MotorCmd(); mc.ParseFromString(payload)
                    checks.motors(mc.throttle)
                    last_motor = list(mc.throttle)
                    if fdm:
                        for i, thr in enumerate(mc.throttle[:2]):
                            fdm[PROP_THROTTLE[i]] = max(0.0, min(1.0, thr))
                elif msg_id == MSG_LOG:
                    line = format_log(decode_log(payload))
                    print(line)
                    checks.fc_log(sim_t, line)
                    if telem is not None:
                        telem.link_text(line)
                elif msg_id in TLM_MSGS:
                    if streams:
                        # The FC is up: it answers telemetry, so it hears commands.
                        for name, hz, axis in streams:
                            ser.write(stream_frame(MSG_IDS[name], hz, axis=AXES.index(axis)))
                            print(f"[bridge] sent stream {name} at {hz} Hz"
                                  + (f", {axis}" if MSG_IDS[name] == MSG_IDS["RateLoop"] else ""))
                        streams = []
                    if gui_sock is not None:
                        # The GUI's plots take the FC's own frames, as off a board.
                        try:
                            gui_sock.sendto(frame(msg_id, payload), (GUI_HOST, args.gui_port))
                        except OSError:
                            pass
                    # Each check runs on the message that carries its data.
                    msg = fc.rx(sim_t, msg_id, payload)
                    if msg_id == MSG_STATUS:
                        fc_armed = msg.armed
                        checks.nav_pos_rx(sim_t, msg.nav_valid)
                    elif msg_id == MSG_ATTITUDE:
                        checks.sat_rx(msg)
                    elif msg_id == MSG_POSITION:
                        checks.nav_rx(fc, fdm)
                    elif msg_id == MSG_BARO:
                        checks.baro_rx(msg)
                    elif msg_id == MSG_GPS_FIX:
                        checks.gps_rx(msg)
                    elif msg_id == MSG_HEARTBEAT:
                        print(format_heartbeat(msg))
                    if now - last_print > 0.5:
                        last_print = now
                        print(fc.summary())
        if telem is not None:
            telem.poll(sim_t)

        # --- shell command over the same link, once the FC is up ---
        if pending_pid and sim_t > args.pid_delay:
            axis, gain, value = pending_pid
            cmd = flapjack_pb2.Command()
            cmd.set_pid.axis = axis
            cmd.set_pid.gain = gain
            cmd.set_pid.value = value
            ser.write(frame(MSG_SHELL_CMD, cmd.SerializeToString()))
            print(f"[bridge] sent set_pid {args.send_pid}")
            pending_pid = None

        # --- step the model / synthesize attitude ---
        if args.dry_run:
            phi, theta, psi = math.radians(20.0), 0.0, 0.0
            p = q = r = gp = gq = gr = u = v = w = udot = vdot = wdot = 0.0
        else:
            # Frozen at the initial condition until the FC arms. Otherwise the
            # model spends the ~20 s the attitude estimate needs to settle
            # integrating ground contact, which has been a route
            # to NaN. The FC still gets a valid level-and-still sample stream,
            # which is what lets the filter converge in the first place.
            held = not (fc_armed or not args.hold_until_armed)
            # Still run() while held, with integration suspended (dt = 0): the
            # state stays at the IC, but the sensor models execute, so GPS and
            # baro noise is drawn fresh each frame as a parked vehicle sees it.
            # Not stepping at all froze one noise sample for the whole hold -
            # every pre-arm fix was the same 3.4 m-off reading, and the FC
            # armed believing it. Toggled on the edge only: JSBSim saves dt when
            # suspending, so suspending twice would save 0 and never resume.
            if held != fdm_suspended:
                if held:
                    fdm.suspend_integration()
                else:
                    fdm.resume_integration()
                fdm_suspended = held
            fdm.run()
            phi = fdm[PROP_PHI]; theta = fdm[PROP_THETA]; psi = fdm[PROP_PSI]
            p = fdm[PROP_P]; q = fdm[PROP_Q]; r = fdm[PROP_R]
            gp = fdm[PROP_GYRO_P]; gq = fdm[PROP_GYRO_Q]; gr = fdm[PROP_GYRO_R]
            if held:
                # A model that has never been stepped has not resolved its gear
                # reaction yet, so it reports the only force it knows about:
                # gravity. wdot comes back as a full -32.2 ft/s^2, which is the
                # model saying the vehicle is in free fall while it sits parked
                # on its gear. Nothing physical reads that.
                #
                # A held vehicle is not accelerating, by definition, so the
                # honest linear acceleration during the hold is zero and the
                # accelerometer reads its 1 g. Taking the frozen model's word
                # instead fed the FC free fall for the whole pre-arm window,
                # which the altitude estimator faithfully integrated to -7.7 m/s
                # before the first real step rescued it.
                u = v = w = udot = vdot = wdot = 0.0
            else:
                u = fdm[PROP_U]; v = fdm[PROP_V]; w = fdm[PROP_W]
                udot = fdm[PROP_UDOT]; vdot = fdm[PROP_VDOT]; wdot = fdm[PROP_WDOT]

        if args.tumble and not fc_armed and sim_t < args.tumble:
            phi, theta, psi, gp, gq, gr = tumble(sim_t, args.tumble, phi, theta, psi)
        accel, gyro, mag = synthesize_sensors(phi, theta, psi, gp, gq, gr, u, v, w, udot, vdot, wdot)
        # Same divergence guard the GPS path has below, and for the same reason:
        # a diverged FDM hands back inf/NaN, struct.pack("<f") RAISES on inf,
        # and that killed the bridge mid-run and took Checks.report() with it -
        # hiding the run's actual verdict behind a crash in a sensor encoder.
        # Measured cost of not having it: three settle-probe runs lost after the
        # vehicle touched down at ~104 s of a 134 s plan, each one healthy up to
        # that point.
        #
        # Go quiet rather than substitute a value. A part that has stopped
        # producing samples is a real thing the FC handles (Imu_Update's
        # data-ready timeout -> "IMU stopped producing data"), whereas feeding
        # it a fabricated attitude would corrupt the estimate under test.
        if not packs_as_f32((*accel, *gyro)):
            if not checks.imu_nonfinite:
                print("[bridge] WARNING: FDM state is not finite - IMU has gone silent "
                      "for the rest of this run (the FDM has diverged)")
            checks.imu_nonfinite += 1
        elif imu_ser is not None:
            imu_ser.write(make_imu_push(accel, gyro))
            acks_due[imu_ser] += 1
        # Mag rides the sensor tick, but the part is what paces Mag_Task: it only
        # raises MEAS_M_DONE for a sample the driver has not already read, and
        # Mag_Task polls at 100 Hz, so pushing at 400 Hz costs the FC nothing.
        if mag_ser is not None and mag_period and due_t >= next_mag and packs_as_f32(mag):
            next_mag += mag_period
            mag_ser.write(make_mag_push(mag))
            acks_due[mag_ser] += 1

        # --- battery monitor, at its own rate ---
        if power_ser is not None and power_period and due_t >= next_power:
            next_power += power_period
            power = {"battery_v": args.battery_v, "ext5v_fault": 0.0}
            if flight_plan is not None:
                armed_at = sim_t if arm_sim_t is None else arm_sim_t
                plan_t = None if arm_sim_t is None else sim_t - arm_sim_t
                power = flight_plan.power_at(power, armed_at, plan_t)
            fault = power["ext5v_fault"] != 0.0
            power_ser.write(make_power_push(power["battery_v"], 0.0, fault))
            acks_due[power_ser] += 1
            checks.power_tx(sim_t, power["battery_v"], fault)

        # --- barometer, at its own rate ---
        # Under --dry-run the pressure is swept rather than held: a constant
        # would satisfy the loopback check even if the FC latched one sample and
        # stopped updating, so a moving value is what makes the bring-up test
        # actually prove the chain is live. +/-200 Pa is about +/-17 m.
        if baro_period and due_t >= next_baro:
            next_baro += baro_period
            if args.dry_run:
                baro_pa = 101325.0 - 200.0 * math.sin(2.0 * math.pi * sim_t / 10.0)
                baro_temp_c = 15.0
            else:
                baro_pa = fdm[PROP_BARO_PA]
                baro_temp_c = fdm[PROP_BARO_TEMP_C]
            if baro_ser is not None:
                baro_ser.write(make_baro_push(baro_pa, baro_temp_c))
                acks_due[baro_ser] += 1
                checks.baro_tx(baro_pa)

        # --- GPS: real UBX NAV-PVT on its own wire, one frame per fix ---
        # Nothing goes out before the FC's first telemetry frame. At sim t=0 the
        # FC has only just left reset and its GPS UART is not receiving yet (it
        # comes up ~18 ms in), so the first fix would be dropped on the floor. A
        # real receiver never starts talking at the FC's reset instant. Telemetry
        # rather than a fixed delay: it only flows once the scheduler runs, and
        # Gps_Task outranks the telemetry task, so Gps_Init has the UART up by
        # then however long boot takes. Holding next_gps at now rather than
        # skipping keeps the backlog from bursting out one frame per tick.
        if gps_ser is not None and fc.first_t is None:
            next_gps = due_t
        if gps_ser is not None and gps_period and due_t >= next_gps and fc.first_t is not None:
            next_gps += gps_period
            if args.dry_run:
                # Fixed position; the sweep that makes the baro check meaningful
                # is not needed here because the fix carries a satellite count
                # and both coordinates, so a stale echo cannot match by accident.
                gps_lat, gps_lon, gps_alt = 37.6189, -122.3750, 100.0
                gps_vn = gps_ve = gps_vd = 0.0
            else:
                gps_lat = fdm[PROP_GPS_LAT_RAD] * RAD2DEG
                gps_lon = fdm[PROP_GPS_LON_RAD] * RAD2DEG
                gps_alt = fdm[PROP_GPS_ALT_M]
                gps_vn = fdm[PROP_GPS_VN]
                gps_ve = fdm[PROP_GPS_VE]
                gps_vd = fdm[PROP_GPS_VD]
            # A diverged FDM hands back NaN, and ubx's integer encoder does
            # round() on it - which raises, kills the bridge mid-run and
            # takes Checks.report() with it, hiding the actual failure behind a
            # crash in the sensor encoder. Go quiet instead: a receiver that has
            # stopped producing fixes is a real thing the FC already handles
            # (GPS_FIX_TIMEOUT_US -> Gps_HasFix), and staying alive means the run
            # still reaches its verdict.
            if not packs_as_f32((gps_lat, gps_lon, gps_alt, gps_vn, gps_ve, gps_vd)):
                if not checks.gps_nonfinite:
                    print("[bridge] WARNING: FDM position is not finite - GPS has gone "
                          "silent for the rest of this run (the FDM has diverged)")
                checks.gps_nonfinite += 1
            else:
                gps_ser.write(ubx.nav_pvt(gps_lat, gps_lon, gps_alt, (gps_vn, gps_ve, gps_vd),
                                          sats=GPS_SATS, h_acc_m=GPS_H_ACC_M,
                                          v_acc_m=GPS_V_ACC_M, s_acc_mps=GPS_S_ACC_MPS,
                                          itow_ms=round(sim_t * 1000.0)))
                checks.gps_tx(gps_lat, gps_lon, GPS_SATS)

        # --- sticks from the GUI, when someone is flying this run by hand ---
        if gui_sock is not None:
            rc, gui_frames = poll_gui_rc(gui_sock)
            for f in gui_frames:
                ser.write(f)
            if rc is not None:
                if gui_rc is None:
                    print("[bridge] flying the GUI's sticks")
                gui_rc, gui_rc_at = rc, now
            elif gui_rc is not None and now - gui_rc_at > GUI_RC_TIMEOUT:
                print("[bridge] GUI sticks stale - back to the bridge's own")
                gui_rc = None

        # --- RC: mimic a real pilot's arming gesture ---
        # The FC refuses to arm unless throttle is at or below ARM_THROTTLE_MAX
        # (1100us) while AUX1 is high - a safety interlock so nothing spins up
        # the instant it arms. Raising throttle and the arm switch together (as
        # this used to) is rejected forever. Hold throttle down with the switch
        # up, wait for the FC to report armed, and only then go to hover.
        # The FC owns the arming interlock: it refuses to arm until the attitude
        # estimate has stopped moving and throttle is at or below
        # ARM_THROTTLE_MAX (1100us), and it holds a raised switch as a standing
        # request until its own gate opens (tasks/mission/mission.c). So the
        # bridge just behaves like a pilot - throttle down, switch up, wait.
        if not fc_armed and arm_sim_t is not None:
            # No plan disarms, and the pre-arm branch below would only re-arm or
            # wait forever, so a disarm ends the run as a failure.
            print(f"[bridge] FC disarmed at sim t={sim_t:.1f}s, during the plan")
            checks.disarmed_at = sim_t
            return checks.report(armed_ever=True) | gates.report()
        if not fc_armed and flight_plan is not None and sim_t > ARM_TIMEOUT_S:
            print(f"[bridge] FC not armed after {ARM_TIMEOUT_S:.0f}s sim")
            return checks.report(armed_ever=False) | gates.report()
        if not fc_armed:
            # Pre-arm hold. The plan clock has not started - arming is a barrier,
            # not a timestamp, because the FC's attitude-settle gate takes an
            # amount of time that is not fixed run to run.
            if sim_t < args.arm_delay:
                channels = rc_channels(0.0, armed=False)        # settle, disarmed
            else:
                if not armed_sent:
                    print("[bridge] arm switch high, throttle low - waiting for FC to arm")
                    armed_sent = True
                channels = rc_channels(0.0, armed=True)         # throttle LOW + AUX1 high
        else:
            if arm_sim_t is None:
                arm_sim_t = sim_t
                what = f"flying plan '{flight_plan.name}'" if flight_plan else "going to hover throttle"
                print(f"[bridge] FC armed at sim t={sim_t:.1f}s - {what}")
                hover_sent = True
            plan_t = sim_t - arm_sim_t
            if flight_plan is not None:
                if plan_t > flight_plan.total_time:
                    print(f"[bridge] plan '{flight_plan.name}' complete at t={plan_t:.1f}s")
                    return checks.report(armed_ever=True) | gates.report()
                channels = flight_plan.channels_at(plan_t)
                # Gated against TRUTH, and against the plan's own commanded
                # value - never against the FC's echo of either. The FC's own
                # estimate rides along as `est` for the est_* gates, which are
                # the one place the two are compared head to head.
                att = fc.attitude
                est_euler = None
                if att is not None and fc.status is not None and (fc.status.nav_valid & NAV_VALID_ATTITUDE):
                    est_euler = (att.euler[0], att.euler[1], att.euler[2])
                if fdm is not None:
                    gates.update(plan_t, channels, {
                        "roll_deg": phi * RAD2DEG,
                        "pitch_deg": theta * RAD2DEG,
                        "yaw_rate_dps": r * RAD2DEG,
                        "climb_mps": fdm["velocities/h-dot-fps"] * FT2M,
                        "alt_m": fdm["position/h-sl-meters"],
                        "heading_deg": psi * RAD2DEG,
                        # Body lateral/vertical acceleration, for reconstructing
                        # what the accelerometer sees. An accel-referenced filter
                        # can only ever measure the APPARENT vertical, so this is
                        # what separates "the estimate is broken" from "the accel
                        # cannot see bank while the vehicle is translating".
                        "vdot_mps2": vdot * FT2M,
                        "wdot_mps2": wdot * FT2M,
                    }, est=est_euler,
                       residual=None if att is None else att.accel_residual_deg,
                       sp=None if att is None else tuple(att.setpoint_euler))
                    if gates.abort:
                        return checks.report(armed_ever=True) | gates.report()
            else:
                channels = rc_channels(args.hover_throttle, armed=True)

        # Last word, over the hover hold and over a plan alike: the sticks are
        # whatever the pilot is holding, and a GUI attached to a plan run is a
        # deliberate act. Only the four sticks move - AUX1 stays as computed
        # above, so arming and disarming still follow the FC's own interlock.
        if gui_rc is not None:
            apply_gui_rc(channels, gui_rc)

        # Paced to a realistic link rate rather than the sensor rate: one whole
        # frame per write, never split, so the FC's length-driven deframer sees
        # exactly what a receiver would put on the wire.
        if args.rc_stop is not None and rc_ser is not None and sim_t >= args.rc_stop:
            print(f"[bridge] cutting CRSF at t={sim_t:.1f}s - receiver failsafe")
            rc_ser.close()
            rc_ser = None

        if args.gps_stop is not None and gps_ser is not None and sim_t >= args.gps_stop:
            print(f"[bridge] cutting NAV-PVT at t={sim_t:.1f}s - dead receiver")
            gps_ser.close()
            gps_ser = None
            checks.gps_stopped = True

        if rc_ser is not None and due_t >= next_rc:
            next_rc += rc_period
            rc_ser.write(crsf.rc_frame(channels))

        if fdm is not None:
            checks.state(fdm["position/h-agl-ft"], (phi, theta, psi), fc_armed, sim_t)

        # --- publish state to the flight GUI, on its own wire ---
        if gui_sock is not None and now >= next_gui:
            next_gui = now + gui_period
            # Truth altitude is referenced to the FC's own pressure datum so it
            # shares a zero with the estimate the GUI plots it against. Before
            # that datum exists the FDM is still frozen at its IC, so ground
            # level is both the honest answer and the same one the datum will be.
            h_sl = fdm["position/h-sl-meters"] if fdm is not None else 0.0
            datum = checks.nav_alt_datum_m
            truth_alt = h_sl - (datum if datum is not None else h_sl)
            # A datagram nobody is listening for draws an ICMP port-unreachable,
            # which Winsock then reports as an error on the NEXT send. The GUI
            # not being up is the normal case, so drop the packet rather than
            # let a viewer end a flight.
            try:
                gui_sock.sendto(
                    make_gui_packet(sim_t, (phi, theta, psi), truth_alt,
                                    fc, last_servo, last_motor,
                                    (fdm["velocities/v-north-fps"] * FT2M,
                                     fdm["velocities/v-east-fps"] * FT2M)
                                    if fdm is not None else None),
                    (GUI_HOST, args.gui_port))
            except OSError:
                pass

        # --- advance the clock ---
        # In lock-step this is where the FC runs: everything above was this
        # tick's input, and the next pass reads what it did with it.
        tick += 1
        sim_t = tick * dt
        if clock is not None:
            # Every part must have taken its sample before the step starts, or
            # a sample can slip into the next step.
            for s, n in acks_due.items():
                if len(s.read(n)) != n:
                    raise SystemExit(f"lock-step: an emulated part did not acknowledge its "
                                     f"sample within {SAMPLE_ACK_TIMEOUT_S:.0f} s - is Renode "
                                     f"still running?")
            acks_due.clear()
            clock.run_for(dt)
            if not args.realtime:
                continue
        else:
            # Unread acks would fill the socket until the part's receive
            # thread blocked writing the next one and stopped taking samples.
            for s in acks_due:
                s.read(4096)
            acks_due.clear()
        next_tick += dt
        sleep = next_tick - time.perf_counter()
        if sleep > 0:
            time.sleep(sleep)
        else:
            next_tick = time.perf_counter()  # fell behind; resync


if __name__ == "__main__":
    sys.exit(main())
