#include "tasks/gcs/telemetry.h"

#include "tasks/gcs/gcs.h"

#include "common/maths.h"
#include "umsg_actuator.h"
#include "umsg_attitude.h"
#include "umsg_mission.h"
#include "umsg_nav.h"
#include "umsg_power.h"
#include "umsg_rc.h"
#include "umsg_sensors.h"

#include "flapjack.pb.h"
#include "pb_encode.h"

#include "FreeRTOS.h"
#include "task.h"

#include <string.h>

STATIC_ASSERT (FLAPJACK_PB_H_MAX_SIZE <= GCS_MAX_PAYLOAD, "a telemetry message outgrew GCS_MAX_PAYLOAD");

/* Also the latency of an arm edge reaching the ground, which the SIL's arm
 * barrier waits on. */
#define TELEMETRY_PERIOD_MS 20U

/* Control publishes actuator.outputs at the IMU rate, 400 Hz in the SIL, so 8
 * land per iteration. Twice that, because a full queue drops the newest
 * outputs, and the saturation they carry is what Attitude reports. */
#define TELEMETRY_ACTUATOR_QUEUE_DEPTH 16U

/* Takes in whatever its topics published since the last call and returns true
 * when that is news worth sending. `sent` says the previous content went out,
 * for a field that accumulates between sends. */
typedef bool (*TelemetryUpdate_t) (void* pMsg, bool sent);

typedef struct {
    uint8_t             id;
    pb_msgdesc_t const* fields;
    void*               pMsg;
    TelemetryUpdate_t   Update;
    uint16_t            minPeriodMs;   // news waits until this long after the last send
    uint16_t            keepaliveMs;   // sent this long after the last send, news or not; 0 never
} TelemetryMsg_t;

typedef struct {
    TickType_t lastSent;
    bool       pending;   // news that has not gone out yet
    bool       sent;
} TelemetrySlot_t;

static struct {
    umsg_sub_handle_t att, sp, act;
    umsg_sub_handle_t pos;
    umsg_sub_handle_t gps;
    umsg_sub_handle_t baro;
    umsg_sub_handle_t origin;
    umsg_sub_handle_t mission, rc, statusAtt, statusPos;
    umsg_sub_handle_t battery;
    umsg_sub_handle_t imuStatus;
} s_sub;

static Attitude s_attitude = Attitude_init_zero;
static Position s_position = Position_init_zero;
static GpsFix   s_gpsFix   = GpsFix_init_zero;
static Baro     s_baro     = Baro_init_zero;
static Origin   s_origin   = Origin_init_zero;
static Status   s_status   = Status_init_zero;
static Power    s_power    = Power_init_zero;
static Health   s_health   = Health_init_zero;

static void Telemetry_QuatToEulerDeg (float const quat[4], float euler[3]) {
    Vec4f q = { .q1 = quat[0], .q2 = quat[1], .q3 = quat[2], .q4 = quat[3] };
    Vec3f e;
    Quat_ToEulerDeg (&q, &e);
    euler[0] = e.roll;
    euler[1] = e.pitch;
    euler[2] = e.yaw;
}

static bool Telemetry_UpdateAttitude (void* pMsg, bool sent) {
    Attitude* p = pMsg;

    if (sent) {
        p->mixer_sat = 0U;
    }
    umsg_actuator_outputs_t act;
    while (umsg_actuator_outputs_receive (s_sub.act, &act, 0)) {
        p->mixer_sat |= act.saturation;
    }
    umsg_attitude_setpoint_t sp;
    if (umsg_attitude_setpoint_receive (s_sub.sp, &sp, 0)) {
        Telemetry_QuatToEulerDeg (sp.quat, p->setpoint_euler);
    }
    umsg_nav_attitude_t att;
    if (!umsg_nav_attitude_receive (s_sub.att, &att, 0)) {
        return false;
    }
    Telemetry_QuatToEulerDeg (att.quat, p->euler);
    p->accel_residual_deg = att.accel_residual_deg;
    return true;
}

static bool Telemetry_UpdatePosition (void* pMsg, bool sent) {
    Position* p = pMsg;
    (void)sent;

    umsg_nav_position_t pos;
    if (!umsg_nav_position_receive (s_sub.pos, &pos, 0)) {
        return false;
    }
    memcpy (p->pos_ned, pos.pos_ned, sizeof (p->pos_ned));
    memcpy (p->vel_ned, pos.vel_ned, sizeof (p->vel_ned));
    return true;
}

static bool Telemetry_UpdateGpsFix (void* pMsg, bool sent) {
    GpsFix* p = pMsg;
    (void)sent;

    umsg_sensors_gps_t gps;
    if (!umsg_sensors_gps_receive (s_sub.gps, &gps, 0)) {
        return false;
    }
    p->lat  = gps.lat;
    p->lon  = gps.lon;
    p->alt  = gps.alt;
    p->sats = gps.sats;
    return true;
}

static bool Telemetry_UpdateBaro (void* pMsg, bool sent) {
    Baro* p = pMsg;
    (void)sent;

    umsg_sensors_baro_t baro;
    if (!umsg_sensors_baro_receive (s_sub.baro, &baro, 0)) {
        return false;
    }
    p->pressure_pa = baro.pressure;
    return true;
}

// Nav republishes the origin with every fix, so news is a change, compared
// bit for bit: any difference at all is a new origin.
static bool Telemetry_UpdateOrigin (void* pMsg, bool sent) {
    Origin* p = pMsg;
    (void)sent;

    umsg_nav_origin_t origin;
    if (!umsg_nav_origin_receive (s_sub.origin, &origin, 0) ||
        (memcmp (&origin.lat, &p->lat, sizeof (p->lat)) == 0 &&
         memcmp (&origin.lon, &p->lon, sizeof (p->lon)) == 0)) {
        return false;
    }
    p->lat = origin.lat;
    p->lon = origin.lon;
    return true;
}

static bool Telemetry_UpdateStatus (void* pMsg, bool sent) {
    static uint32_t s_attValid;
    static uint32_t s_posValid;
    Status* p    = pMsg;
    Status  prev = *p;
    (void)sent;

    umsg_mission_state_t mission;
    if (umsg_mission_state_receive (s_sub.mission, &mission, 0)) {
        p->armed = mission.armed != 0U;
    }
    umsg_rc_manual_t rc;
    if (umsg_rc_manual_receive (s_sub.rc, &rc, 0)) {
        p->rc_link_up = rc.link_ok != 0U;
    }
    umsg_nav_attitude_t att;
    if (umsg_nav_attitude_receive (s_sub.statusAtt, &att, 0)) {
        s_attValid = att.valid;
    }
    umsg_nav_position_t pos;
    if (umsg_nav_position_receive (s_sub.statusPos, &pos, 0)) {
        s_posValid = pos.valid;
    }
    p->nav_valid = s_attValid | s_posValid;
    return p->armed != prev.armed || p->rc_link_up != prev.rc_link_up || p->nav_valid != prev.nav_valid;
}

// Volts and amps move on every sample, so only present and the fault are news.
static bool Telemetry_UpdatePower (void* pMsg, bool sent) {
    Power* p = pMsg;
    (void)sent;

    umsg_power_battery_t battery;
    if (!umsg_power_battery_receive (s_sub.battery, &battery, 0)) {
        return false;
    }
    bool present = battery.present != 0U;
    bool fault   = battery.ext5v_fault != 0U;
    bool news    = present != p->present || fault != p->ext5v_fault;
    p->bus_v       = battery.bus_v;
    p->current_a   = battery.current_a;
    p->present     = present;
    p->ext5v_fault = fault;
    return news;
}

static bool Telemetry_UpdateHealth (void* pMsg, bool sent) {
    Health* p = pMsg;
    (void)sent;

    umsg_sensors_imu_status_t imuStatus;
    if (umsg_sensors_imu_status_receive (s_sub.imuStatus, &imuStatus, 0)) {
        p->imu_count = imuStatus.sample_count;
    }
    p->baro_count = umsg_sensors_baro_count ();
    p->gps_count  = umsg_sensors_gps_count ();
    return false;
}

/* The rates. Attitude and Position at 50 Hz, the sensors as they sample, and
 * the slow state on change with a keepalive, so a ground station that connects
 * late still learns the arm state and the origin. */
static TelemetryMsg_t const s_msgs[] = {
    { GCS_MSG_ATTITUDE, Attitude_fields, &s_attitude, Telemetry_UpdateAttitude, 20U, 0U },
    { GCS_MSG_POSITION, Position_fields, &s_position, Telemetry_UpdatePosition, 20U, 0U },
    { GCS_MSG_GPS_FIX,  GpsFix_fields,   &s_gpsFix,   Telemetry_UpdateGpsFix,   0U,  0U },
    { GCS_MSG_BARO,     Baro_fields,     &s_baro,     Telemetry_UpdateBaro,     0U,  0U },
    { GCS_MSG_ORIGIN,   Origin_fields,   &s_origin,   Telemetry_UpdateOrigin,   0U,  1000U },
    { GCS_MSG_STATUS,   Status_fields,   &s_status,   Telemetry_UpdateStatus,   0U,  1000U },
    { GCS_MSG_POWER,    Power_fields,    &s_power,    Telemetry_UpdatePower,    0U,  500U },
    { GCS_MSG_HEALTH,   Health_fields,   &s_health,   Telemetry_UpdateHealth,   0U,  1000U },
};
#define TELEMETRY_NUM_MSGS (sizeof (s_msgs) / sizeof (s_msgs[0]))

static TelemetrySlot_t s_slots[TELEMETRY_NUM_MSGS];
static TickType_t      s_next;   // when the next pass is due

static bool Telemetry_Send (TelemetryMsg_t const* pMsg) {
    uint8_t payload[GCS_MAX_PAYLOAD];
    pb_ostream_t os = pb_ostream_from_buffer (payload, sizeof (payload));
    return pb_encode (&os, pMsg->fields, pMsg->pMsg) &&
           Gcs_SendFrame (pMsg->id, payload, (uint8_t)os.bytes_written) == eSTATUS_SUCCESS;
}

void Telemetry_Init (void) {

    // Depth 1 keeps the newest, except where every sample counts.
    s_sub.att       = umsg_nav_attitude_subscribe (1, 1);
    s_sub.sp        = umsg_attitude_setpoint_subscribe (1, 1);
    s_sub.act       = umsg_actuator_outputs_subscribe (1, TELEMETRY_ACTUATOR_QUEUE_DEPTH);
    s_sub.pos       = umsg_nav_position_subscribe (1, 1);
    s_sub.gps       = umsg_sensors_gps_subscribe (1, 1);
    s_sub.baro      = umsg_sensors_baro_subscribe (1, 1);
    s_sub.origin    = umsg_nav_origin_subscribe (1, 1);
    s_sub.mission   = umsg_mission_state_subscribe (1, 1);
    s_sub.rc        = umsg_rc_manual_subscribe (1, 1);
    s_sub.statusAtt = umsg_nav_attitude_subscribe (1, 1);
    s_sub.statusPos = umsg_nav_position_subscribe (1, 1);
    s_sub.battery   = umsg_power_battery_subscribe (1, 1);
    s_sub.imuStatus = umsg_sensors_imu_status_subscribe (1, 1);

    s_next = xTaskGetTickCount ();
    // Backdated by its keepalive, so each keepalive message goes out at once.
    for (uint32_t i = 0U; i < TELEMETRY_NUM_MSGS; i++) {
        s_slots[i].lastSent = s_next - pdMS_TO_TICKS (s_msgs[i].keepaliveMs);
    }
}

uint32_t Telemetry_Update (void) {

    TickType_t tick = xTaskGetTickCount ();
    int32_t    wait = (int32_t)(s_next - tick);
    if (wait > 0) {
        return (uint32_t)wait;
    }

    // The scheduled time, not the tick count: a late pass must not make the
    // next one read 19 ms and skip a 50 Hz message.
    TickType_t now = s_next;
    for (uint32_t i = 0U; i < TELEMETRY_NUM_MSGS; i++) {
        TelemetryMsg_t const* pMsg  = &s_msgs[i];
        TelemetrySlot_t*      pSlot = &s_slots[i];

        pSlot->pending |= pMsg->Update (pMsg->pMsg, pSlot->sent);
        pSlot->sent = false;

        TickType_t since = now - pSlot->lastSent;
        bool news        = pSlot->pending && since >= pdMS_TO_TICKS (pMsg->minPeriodMs);
        bool keepalive   = pMsg->keepaliveMs != 0U && since >= pdMS_TO_TICKS (pMsg->keepaliveMs);
        if ((news || keepalive) && Telemetry_Send (pMsg)) {
            pSlot->lastSent = now;
            pSlot->pending  = false;
            pSlot->sent     = true;
        }
    }

    // A pass that ran more than a period late skips the ones it missed rather
    // than sending them back to back.
    do {
        s_next += pdMS_TO_TICKS (TELEMETRY_PERIOD_MS);
    } while ((int32_t)(s_next - tick) <= 0);
    return (uint32_t)(s_next - tick);
}
