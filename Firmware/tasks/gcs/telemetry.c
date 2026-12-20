#include "tasks/gcs/telemetry.h"

#include "tasks/gcs/gcs.h"

#include "common/maths.h"
#include "umsg_actuator.h"
#include "umsg_attitude.h"
#include "umsg_control.h"
#include "umsg_gcs.h"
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
               Heartbeat_size <= GCS_MAX_PAYLOAD && Actuators_size <= GCS_MAX_PAYLOAD &&
               RateLoop_size <= GCS_MAX_PAYLOAD &&
               MagRaw_size <= GCS_MAX_PAYLOAD,
               "a telemetry message outgrew GCS_MAX_PAYLOAD");

/* The fastest any message goes, 100 Hz: enough to see the rate loop's step
 * response, and a 200 Hz tuning set would take about 70% of the debug UART.
 * Also the latency of an arm edge reaching the ground, which the SIL's arm
 * barrier waits on. */
#define TELEMETRY_PERIOD_MS 10U

/* Control publishes actuator.outputs at the IMU rate, 800 Hz on the board, so 8
 * land per pass. Twice that, because a full queue drops the newest outputs, and
 * the saturation they carry is what Attitude reports. */
#define TELEMETRY_ACTUATOR_QUEUE_DEPTH 16U

/* Stream commands waiting for the next pass. The GUI's tuning toggle sends
 * two at once. */
#define TELEMETRY_STREAM_QUEUE_DEPTH 8U

/* A period: TLM_OFF sends nothing, keepalive included; 0 sends each piece of
 * news as it comes. */
#define TLM_OFF UINT16_MAX
#define TLM_HZ(hz) ((uint16_t)(1000U / (hz)))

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
    uint16_t            periodMs;      // news waits until this long after the last send
    uint16_t            keepaliveMs;   // sent this long after the last send, news or not; 0 never
} TelemetryMsg_t;

typedef struct {
    TickType_t lastSent;
    uint16_t   periodMs;   // the table's, until a stream command changes it
    bool       pending;    // news that has not gone out yet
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
    umsg_sub_handle_t rateLoop, mag;
    umsg_sub_handle_t stream;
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
static Actuators s_actuators = Actuators_init_zero;
static RateLoop  s_rateLoop  = RateLoop_init_zero;
static MagRaw    s_magRaw    = MagRaw_init_zero;

/* The newest actuator.outputs, which Attitude's update drains for the
 * saturation it ORs, and whether it is news to Actuators. */
static umsg_actuator_outputs_t s_lastAct;
static bool                    s_actNews;

// The axis RateLoop carries, as the last stream command for it chose.
static uint8_t s_rateLoopAxis = Axis_ROLL;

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
    while (umsg_actuator_outputs_receive (s_sub.act, &s_lastAct, 0)) {
        p->mixer_sat |= s_lastAct.saturation;
        s_heartbeat.mixer_sat |= s_lastAct.saturation;
        s_actNews = true;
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
    p->timestamp_us       = att.timestamp_us;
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
    p->timestamp_us = pos.timestamp_us;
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

// After Attitude in the table: its update drains the outputs.
static bool Telemetry_UpdateActuators (void* pMsg, bool sent) {
    Actuators* p = pMsg;
    (void)sent;

    if (!s_actNews) {
        return false;
    }
    s_actNews       = false;
    p->timestamp_us = s_lastAct.timestamp_us;
    for (uint32_t i = 0U; i < 2U; i++) {
        p->motor[i]    = s_lastAct.motor[i];
        p->servo_us[i] = s_lastAct.servo_us[i];
    }
    p->saturation = s_lastAct.saturation;
    return true;
}

static bool Telemetry_UpdateRateLoop (void* pMsg, bool sent) {
    RateLoop* p = pMsg;
    (void)sent;

    umsg_control_rate_loop_t loop;
    if (!umsg_control_rate_loop_receive (s_sub.rateLoop, &loop, 0)) {
        return false;
    }
    uint8_t const k = s_rateLoopAxis;
    p->timestamp_us = loop.timestamp_us;
    p->axis         = (Axis)k;
    p->setpoint_dps = loop.setpoint_dps[k];
    p->gyro_dps     = loop.gyro_dps[k];
    p->p            = loop.p[k];
    p->i            = loop.i[k];
    p->d            = loop.d[k];
    p->output       = loop.output[k];
    return true;
}

static bool Telemetry_UpdateMagRaw (void* pMsg, bool sent) {
    MagRaw* p = pMsg;
    (void)sent;

    umsg_sensors_mag_t mag;
    if (!umsg_sensors_mag_receive (s_sub.mag, &mag, 0)) {
        return false;
    }
    p->timestamp_us = mag.timestamp_us;
    memcpy (p->field_ut, mag.raw, sizeof (p->field_ut));
    return true;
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

/*
 * The rates, the same on every link. Attitude, Position and Actuators at 50 Hz,
 * the sensors as they sample, and the slow state on change with a keepalive, so
 * a ground station that connects late still learns the arm state and the
 * origin. The Heartbeat every 5 s, and at once when asked. About 6 kB/s armed,
 * inside the telemetry radio's 10 kB/s budget. RateLoop and MagRaw are off
 * until a stream command asks for them.
 */
static TelemetryMsg_t const s_msgs[] = {
    { GCS_MSG_ATTITUDE,  Attitude_fields,  &s_attitude,  Telemetry_UpdateAttitude,  TLM_HZ (50), 0U },
    { GCS_MSG_POSITION,  Position_fields,  &s_position,  Telemetry_UpdatePosition,  TLM_HZ (50), 0U },
    { GCS_MSG_GPS_FIX,   GpsFix_fields,    &s_gpsFix,    Telemetry_UpdateGpsFix,    0U,          0U },
    { GCS_MSG_BARO,      Baro_fields,      &s_baro,      Telemetry_UpdateBaro,      0U,          0U },
    { GCS_MSG_ORIGIN,    Origin_fields,    &s_origin,    Telemetry_UpdateOrigin,    0U,          1000U },
    { GCS_MSG_STATUS,    Status_fields,    &s_status,    Telemetry_UpdateStatus,    0U,          1000U },
    { GCS_MSG_POWER,     Power_fields,     &s_power,     Telemetry_UpdatePower,     0U,          500U },
    { GCS_MSG_HEALTH,    Health_fields,    &s_health,    Telemetry_UpdateHealth,    0U,          1000U },
    { GCS_MSG_HEARTBEAT, Heartbeat_fields, &s_heartbeat, Telemetry_UpdateHeartbeat, 0U,          5000U },
    { GCS_MSG_ACTUATORS, Actuators_fields, &s_actuators, Telemetry_UpdateActuators, TLM_HZ (50), 0U },
    { GCS_MSG_RATE_LOOP, RateLoop_fields,  &s_rateLoop,  Telemetry_UpdateRateLoop,  TLM_OFF,     0U },
    { GCS_MSG_MAG_RAW,   MagRaw_fields,    &s_magRaw,    Telemetry_UpdateMagRaw,    TLM_OFF,     0U },
};
#define TELEMETRY_NUM_MSGS (sizeof (s_msgs) / sizeof (s_msgs[0]))

static TelemetrySlot_t s_slots[TELEMETRY_NUM_MSGS];
static TickType_t      s_next;   // when the next pass is due

/* A stream command (command.c checked it). Rates past one a pass run at one a
 * pass. */
static void Telemetry_ApplyStream (umsg_gcs_stream_t const* pReq) {
    for (uint32_t i = 0U; i < TELEMETRY_NUM_MSGS; i++) {
        if (s_msgs[i].id != pReq->msg_id) {
            continue;
        }
        s_slots[i].periodMs = pReq->reset      ? s_msgs[i].periodMs :
                              (pReq->hz == 0U) ? TLM_OFF :
                                                 (uint16_t)(1000U / pReq->hz);
        if (pReq->msg_id == GCS_MSG_RATE_LOOP && !pReq->reset) {
            s_rateLoopAxis = pReq->axis;
        }
    }
}

static bool Telemetry_Send (TelemetryMsg_t const* pMsg) {
    // Static: only gcstx runs telemetry, and its stack should not grow with
    // GCS_MAX_PAYLOAD.
    static uint8_t payload[GCS_MAX_PAYLOAD];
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
    s_sub.rateLoop  = umsg_control_rate_loop_subscribe (1, 1);
    s_sub.mag       = umsg_sensors_mag_subscribe (1, 1);
    s_sub.stream    = umsg_gcs_stream_subscribe (1, TELEMETRY_STREAM_QUEUE_DEPTH);

    umsg_control_status_t const noControl = { 0 };
    Telemetry_TakeCounts (&s_hbFrom, &noControl);
    s_hbNow = s_hbFrom;

    s_next = xTaskGetTickCount ();
    // Backdated by its keepalive, so each keepalive message goes out at once.
    // Not the Heartbeat: its rates need a whole window behind them.
    for (uint32_t i = 0U; i < TELEMETRY_NUM_MSGS; i++) {
        bool const backdate = s_msgs[i].id != GCS_MSG_HEARTBEAT;
        s_slots[i].lastSent = s_next - (backdate ? pdMS_TO_TICKS (s_msgs[i].keepaliveMs) : 0U);
        s_slots[i].periodMs = s_msgs[i].periodMs;
    }
}

uint32_t Telemetry_Update (void) {

    TickType_t tick = xTaskGetTickCount ();
    int32_t    wait = (int32_t)(s_next - tick);
    if (wait > 0) {
        return (uint32_t)wait;
    }

    umsg_gcs_stream_t req;
    while (umsg_gcs_stream_receive (s_sub.stream, &req, 0)) {
        Telemetry_ApplyStream (&req);
    }

    // The scheduled time, not the tick count: a late pass must not make the
    // next one read 19 ms and skip a 50 Hz message.
    TickType_t now = s_next;
    for (uint32_t i = 0U; i < TELEMETRY_NUM_MSGS; i++) {
        TelemetryMsg_t const* pMsg  = &s_msgs[i];
        TelemetrySlot_t*      pSlot = &s_slots[i];

        pSlot->pending |= pMsg->Update (pMsg->pMsg, pSlot->sent);
        pSlot->sent = false;
        if (pSlot->periodMs == TLM_OFF) {
            pSlot->pending = false;
            continue;
        }

        TickType_t since = now - pSlot->lastSent;
        bool news        = pSlot->pending && since >= pdMS_TO_TICKS (pSlot->periodMs);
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
