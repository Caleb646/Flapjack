#include "tasks/gcs/telemetry.h"

#include "tasks/gcs/gcs.h"

#include "common/maths.h"
#include "umsg_actuator.h"
#include "umsg_attitude.h"
#include "umsg_control.h"
#include "umsg_mission.h"
#include "umsg_nav.h"
#include "umsg_power.h"
#include "umsg_rate.h"
#include "umsg_rc.h"
#include "umsg_sensors.h"
#include "umsg_status.h"

#include "flapjack.pb.h"
#include "pb_encode.h"

#include "FreeRTOS.h"
#include "task.h"

#include <string.h>

// Log_size is the file's largest, and it takes its own path (Gcs_SendLog).
STATIC_ASSERT (Attitude_size <= GCS_MAX_PAYLOAD && Position_size <= GCS_MAX_PAYLOAD &&
               GpsFix_size <= GCS_MAX_PAYLOAD && Baro_size <= GCS_MAX_PAYLOAD &&
               Origin_size <= GCS_MAX_PAYLOAD && Status_size <= GCS_MAX_PAYLOAD &&
               Power_size <= GCS_MAX_PAYLOAD && Health_size <= GCS_MAX_PAYLOAD &&
               Heartbeat_size <= GCS_MAX_PAYLOAD,
               "a telemetry message outgrew GCS_MAX_PAYLOAD");

/* Also the latency of an arm edge reaching the ground, which the SIL's arm
 * barrier waits on. */
#define TELEMETRY_PERIOD_MS 20U

/* Control publishes actuator.outputs at the IMU rate, 400 Hz in the SIL, so 8
 * land per iteration. Twice that, because a full queue drops the newest
 * outputs, and the saturation they carry is what Attitude reports. */
#define TELEMETRY_ACTUATOR_QUEUE_DEPTH 16U

/*
 * The Heartbeat's publish rates, in its hz[] order. Liveness comes from these,
 * not from tasks reporting on themselves: every task that matters publishes
 * once per loop, so one that stalled, or suspended itself after a failed init,
 * reads 0 Hz.
 */
static uint32_t (*const s_topicCount[]) (void) = {
    umsg_sensors_imu_count,   umsg_sensors_mag_count,  umsg_sensors_baro_count,
    umsg_sensors_gps_count,   umsg_rc_manual_count,    umsg_nav_attitude_count,
    umsg_nav_position_count,  umsg_rate_setpoint_count, umsg_mission_state_count,
    umsg_control_status_count,
};
#define TELEMETRY_NUM_RATES (sizeof (s_topicCount) / sizeof (s_topicCount[0]))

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
    umsg_sub_handle_t control, statusReq;
} s_sub;

static Attitude s_attitude = Attitude_init_zero;
static Position s_position = Position_init_zero;
static GpsFix   s_gpsFix   = GpsFix_init_zero;
static Baro     s_baro     = Baro_init_zero;
static Origin   s_origin   = Origin_init_zero;
static Status   s_status   = Status_init_zero;
static Power    s_power    = Power_init_zero;
static Health   s_health   = Health_init_zero;
static Heartbeat s_heartbeat = Heartbeat_init_zero;

/* Where the Heartbeat's rates are counted from, and the counts the last pass took. */
typedef struct {
    uint32_t topics[TELEMETRY_NUM_RATES];
    uint32_t us;
    uint32_t idleUs;
    uint32_t motorWrites;
    uint32_t servoWrites;
} HeartbeatCounts_t;

static HeartbeatCounts_t s_hbFrom;
static HeartbeatCounts_t s_hbNow;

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
        s_heartbeat.mixer_sat |= act.saturation;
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
        // The Heartbeat's too: one subscription, read here.
        s_heartbeat.mode = (uint32_t)mission.mode;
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

static void Telemetry_TakeCounts (HeartbeatCounts_t* pCounts, umsg_control_status_t const* pControl) {
    for (uint32_t i = 0U; i < TELEMETRY_NUM_RATES; i++) {
        pCounts->topics[i] = s_topicCount[i]();
    }
    pCounts->us          = GetMicroseconds ();
    pCounts->idleUs      = ulTaskGetIdleRunTimeCounter ();
    pCounts->motorWrites = pControl->motor_writes;
    pCounts->servoWrites = pControl->servo_writes;
}

/* A rate per second over the time that actually passed. At the lowest priority
 * a pass can land late, and dividing by the nominal period would over-read. */
static uint32_t Telemetry_PerSecond (uint32_t delta, uint32_t usElapsed) {
    return (usElapsed == 0U) ? 0U : (uint32_t)(((uint64_t)delta * 1000000ULL) / usElapsed);
}

/* Rates over the time since the last Heartbeat went out, worked out every pass
 * so the one that goes out is current. News only when the status command asks. */
static bool Telemetry_UpdateHeartbeat (void* pMsg, bool sent) {
    static umsg_control_status_t s_control;
    Heartbeat* p = pMsg;

    if (sent) {
        s_hbFrom     = s_hbNow;
        p->mixer_sat = 0U;
    }
    (void)umsg_control_status_receive (s_sub.control, &s_control, 0);
    Telemetry_TakeCounts (&s_hbNow, &s_control);

    uint32_t const usElapsed = s_hbNow.us - s_hbFrom.us;
    for (uint32_t i = 0U; i < TELEMETRY_NUM_RATES; i++) {
        p->hz[i] = Telemetry_PerSecond (s_hbNow.topics[i] - s_hbFrom.topics[i], usElapsed);
    }
    p->idle_pct = (usElapsed == 0U) ? 0U :
                  (uint32_t)(((uint64_t)(s_hbNow.idleUs - s_hbFrom.idleUs) * 100ULL) / usElapsed);
    p->motor_wr_hz = Telemetry_PerSecond (s_hbNow.motorWrites - s_hbFrom.motorWrites, usElapsed);
    p->servo_wr_hz = Telemetry_PerSecond (s_hbNow.servoWrites - s_hbFrom.servoWrites, usElapsed);
    p->uptime_s    = (uint32_t)(xTaskGetTickCount () / configTICK_RATE_HZ);
    p->heap_free   = (uint32_t)xPortGetFreeHeapSize ();
    p->ctl_init    = s_control.init_ok;
    p->motor_state = (uint32_t)s_control.motor_state;
    // Last in the table, so these took this pass's news already.
    p->has_status  = true;
    p->status      = s_status;
    p->has_power   = true;
    p->power       = s_power;
    p->gps_sats    = s_gpsFix.sats;

    umsg_status_request_t req;
    return umsg_status_request_receive (s_sub.statusReq, &req, 0);
}

/* The rates. Attitude and Position at 50 Hz, the sensors as they sample, and
 * the slow state on change with a keepalive, so a ground station that connects
 * late still learns the arm state and the origin. The Heartbeat every 5 s, and
 * at once when asked. */
static TelemetryMsg_t const s_msgs[] = {
    { GCS_MSG_ATTITUDE, Attitude_fields, &s_attitude, Telemetry_UpdateAttitude, 20U, 0U },
    { GCS_MSG_POSITION, Position_fields, &s_position, Telemetry_UpdatePosition, 20U, 0U },
    { GCS_MSG_GPS_FIX,  GpsFix_fields,   &s_gpsFix,   Telemetry_UpdateGpsFix,   0U,  0U },
    { GCS_MSG_BARO,     Baro_fields,     &s_baro,     Telemetry_UpdateBaro,     0U,  0U },
    { GCS_MSG_ORIGIN,   Origin_fields,   &s_origin,   Telemetry_UpdateOrigin,   0U,  1000U },
    { GCS_MSG_STATUS,   Status_fields,   &s_status,   Telemetry_UpdateStatus,   0U,  1000U },
    { GCS_MSG_POWER,    Power_fields,    &s_power,    Telemetry_UpdatePower,    0U,  500U },
    { GCS_MSG_HEALTH,   Health_fields,   &s_health,   Telemetry_UpdateHealth,   0U,  1000U },
    { GCS_MSG_HEARTBEAT, Heartbeat_fields, &s_heartbeat, Telemetry_UpdateHeartbeat, 0U, 5000U },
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
    s_sub.control   = umsg_control_status_subscribe (1, 1);
    s_sub.statusReq = umsg_status_request_subscribe (1, 1);

    umsg_control_status_t const noControl = { 0 };
    Telemetry_TakeCounts (&s_hbFrom, &noControl);
    s_hbNow = s_hbFrom;

    s_next = xTaskGetTickCount ();
    // Backdated by its keepalive, so each keepalive message goes out at once.
    // Not the Heartbeat: its rates need a whole window behind them.
    for (uint32_t i = 0U; i < TELEMETRY_NUM_MSGS; i++) {
        bool const backdate = s_msgs[i].id != GCS_MSG_HEARTBEAT;
        s_slots[i].lastSent = s_next - (backdate ? pdMS_TO_TICKS (s_msgs[i].keepaliveMs) : 0U);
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
