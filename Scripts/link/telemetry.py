"""The FC's telemetry messages (Firmware/tasks/gcs/telemetry.c) by frame id.

Keep in sync with GCS_MSG_* in Firmware/tasks/gcs/gcs.h.
"""

from proto import flapjack_pb2

MSG_ATTITUDE = 16
MSG_POSITION = 17
MSG_GPS_FIX = 18
MSG_BARO = 19
MSG_ORIGIN = 20
MSG_STATUS = 21
MSG_POWER = 22
MSG_HEALTH = 23

TLM_MSGS = {
    MSG_ATTITUDE: flapjack_pb2.Attitude,
    MSG_POSITION: flapjack_pb2.Position,
    MSG_GPS_FIX: flapjack_pb2.GpsFix,
    MSG_BARO: flapjack_pb2.Baro,
    MSG_ORIGIN: flapjack_pb2.Origin,
    MSG_STATUS: flapjack_pb2.Status,
    MSG_POWER: flapjack_pb2.Power,
    MSG_HEALTH: flapjack_pb2.Health,
}


def decode(msg_id, payload):
    """The telemetry message in a frame, or None for any other id."""
    cls = TLM_MSGS.get(msg_id)
    if cls is None:
        return None
    msg = cls()
    msg.ParseFromString(payload)
    return msg
