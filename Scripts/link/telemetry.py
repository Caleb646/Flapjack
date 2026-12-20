"""The FC's telemetry messages (Firmware/tasks/gcs/telemetry.c) and log records
(Firmware/core/log/logger.c) by frame id, and the one way every tool prints them.

Keep in sync with GCS_MSG_* in Firmware/tasks/gcs/gcs.h.
"""

from link.framing import frame
from proto import flapjack_pb2

MSG_COMMAND = 6
MSG_LOG = 7

MSG_ATTITUDE = 16
MSG_POSITION = 17
MSG_GPS_FIX = 18
MSG_BARO = 19
MSG_ORIGIN = 20
MSG_STATUS = 21
MSG_POWER = 22
MSG_HEALTH = 23
MSG_HEARTBEAT = 24
MSG_ACTUATORS = 25
MSG_RATE_LOOP = 26
MSG_MAG_RAW = 27

TLM_MSGS = {
    MSG_ATTITUDE: flapjack_pb2.Attitude,
    MSG_POSITION: flapjack_pb2.Position,
    MSG_GPS_FIX: flapjack_pb2.GpsFix,
    MSG_BARO: flapjack_pb2.Baro,
    MSG_ORIGIN: flapjack_pb2.Origin,
    MSG_STATUS: flapjack_pb2.Status,
    MSG_POWER: flapjack_pb2.Power,
    MSG_HEALTH: flapjack_pb2.Health,
    MSG_HEARTBEAT: flapjack_pb2.Heartbeat,
    MSG_ACTUATORS: flapjack_pb2.Actuators,
    MSG_RATE_LOOP: flapjack_pb2.RateLoop,
    MSG_MAG_RAW: flapjack_pb2.MagRaw,
}
MSG_IDS = {cls.DESCRIPTOR.name: msg_id for msg_id, cls in TLM_MSGS.items()}

# RateLoop's axis, as the Axis enum in flapjack.proto numbers it.
AXES = ("roll", "pitch", "yaw")

# What the GUI's tuning toggle turns on, at the 100 Hz ceiling the firmware's
# 10 ms telemetry pass allows.
TUNING_STREAMS = (MSG_RATE_LOOP, MSG_ACTUATORS)
TUNING_HZ = 100

# Heartbeat.hz, in order, and CONTROL_MOTORS_* (Firmware/msgs/umsg/defs/control.json).
HB_RATES = ("imu", "mag", "baro", "gps", "rc", "nav", "pos", "guid", "mis", "ctl")
MOTOR_STATES = ("disarmed", "arming", "armed")


def decode(msg_id, payload):
    """The telemetry message in a frame, or None for any other id."""
    cls = TLM_MSGS.get(msg_id)
    if cls is None:
        return None
    msg = cls()
    msg.ParseFromString(payload)
    return msg


def stream_frame(msg_id, hz=0, reset=False, axis=0):
    """A shell command setting one telemetry message's rate until the FC resets:
    hz 0 turns it off, reset restores the default. axis is the index into AXES
    RateLoop carries."""
    cmd = flapjack_pb2.Command()
    cmd.stream.msg_id = msg_id
    cmd.stream.hz = hz
    cmd.stream.reset = reset
    cmd.stream.axis = axis
    return frame(MSG_COMMAND, cmd.SerializeToString())


def decode_log(payload):
    """The Log record in an id 7 frame."""
    rec = flapjack_pb2.Log()
    rec.ParseFromString(payload)
    return rec


def format_log(rec):
    """A log record as one line, the same in every tool:
    [INFO] 12.345 CM7 Mission_Update:88 Armed"""
    try:
        level = flapjack_pb2.LogLevel.Name(rec.level).removeprefix("LEVEL_")
    except ValueError:
        level = str(rec.level)
    return f"[{level}] {rec.uptime_ms / 1000:.3f} CM{rec.core} {rec.function}:{rec.line} {rec.text}"


def format_heartbeat(hb):
    """The FC's HB line, from one Heartbeat."""
    st, pwr = hb.status, hb.power
    rates = " ".join(f"{n}={v}" for n, v in zip(HB_RATES, hb.hz))
    motors = MOTOR_STATES[hb.motor_state] if hb.motor_state < len(MOTOR_STATES) else hb.motor_state
    return " | ".join([
        f"HB up={hb.uptime_s}s heap={hb.heap_free} idle={hb.idle_pct}% armed={int(st.armed)} "
        f"mode={hb.mode} nav_valid={st.nav_valid:#x}",
        f"hz {rates}",
        f"gps sats={hb.gps_sats}",
        f"rc link={int(st.rc_link_up)}",
        f"batt present={int(pwr.present)} {pwr.bus_v * 1000:.0f}mV {pwr.current_a * 1000:.0f}mA "
        f"ext5v_fault={int(pwr.ext5v_fault)}",
        f"ctl init={hb.ctl_init:#x} motors={motors} mot_wr={hb.motor_wr_hz} "
        f"srv_wr={hb.servo_wr_hz} sat={hb.mixer_sat:#x}",
    ])
