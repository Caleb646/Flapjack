#include "tasks/heartbeat/heartbeat.h"

#include "core/core.h"

#include "umsg_control.h"
#include "umsg_mission.h"
#include "umsg_actuator.h"
#include "umsg_nav.h"
#include "umsg_rate.h"
#include "umsg_rc.h"
#include "umsg_sensors.h"
#include "umsg_status.h"

#include "FreeRTOS.h"
#include "task.h"

#include <stdint.h>

/*
 * One status line every 5 s, so a quiet debug UART can be told apart from a
 * hung FC. Otherwise the firmware logs only on events, and it goes silent once
 * it has booted.
 *
 * Liveness comes from topic publish RATES, not from the tasks reporting on
 * themselves. Every task that matters publishes once per loop, so a task that
 * stalled, or suspended itself after a failed init, reads 0 Hz here. The beat
 * itself arriving only proves the scheduler is not saturated, since this task
 * runs at the lowest priority.
 */
#define HEARTBEAT_PERIOD_MS 5000U

typedef enum {
    RATE_IMU,
    RATE_MAG,
    RATE_BARO,
    RATE_GPS,
    RATE_RC,
    RATE_NAV,
    RATE_NAV_POS,
    RATE_GUIDANCE,
    RATE_MISSION,
    RATE_CONTROL,
    RATE_COUNT
} eRate_t;

static uint32_t (*const s_TopicCount[RATE_COUNT]) (void) = {
    [RATE_IMU]      = umsg_sensors_imu_count,
    [RATE_MAG]      = umsg_sensors_mag_count,
    [RATE_BARO]     = umsg_sensors_baro_count,
    [RATE_GPS]      = umsg_sensors_gps_count,
    [RATE_RC]       = umsg_rc_manual_count,
    [RATE_NAV]      = umsg_nav_attitude_count,
    [RATE_NAV_POS]  = umsg_nav_position_count,
    [RATE_GUIDANCE] = umsg_rate_setpoint_count,
    [RATE_MISSION]  = umsg_mission_state_count,
    [RATE_CONTROL]  = umsg_control_status_count,
};

static char const* const s_MotorStateName[] = {
    [CONTROL_MOTORS_DISARMED] = "disarmed",
    [CONTROL_MOTORS_ARMING]   = "arming",
    [CONTROL_MOTORS_ARMED]    = "armed",
};

/* Static rather than on the stack: the message copies alone are ~200 B. */
typedef struct {
    umsg_sub_handle_t     attSub;
    umsg_sub_handle_t     posSub;
    umsg_sub_handle_t     missionSub;
    umsg_sub_handle_t     gpsSub;
    umsg_sub_handle_t     rcSub;
    umsg_sub_handle_t     controlSub;
    umsg_sub_handle_t     actSub;
    umsg_sub_handle_t     statusSub;
    umsg_nav_attitude_t   att;
    umsg_nav_position_t   pos;
    umsg_mission_state_t  mission;
    umsg_sensors_gps_t    gps;
    umsg_rc_manual_t      rc;
    umsg_control_status_t control;
    umsg_actuator_outputs_t act;
    uint32_t              prevCount[RATE_COUNT];
    uint32_t              prevMotorWrites;
    uint32_t              prevServoWrites;
    uint32_t              prevIdleUs;
    unsigned int          idlePct;
    uint32_t              usPrev;
} Heartbeat_t;

static Heartbeat_t s_Hb;

/* A rate per second over the time that actually passed. At the lowest priority
 * a beat can land late, and dividing by the nominal period would over-read. */
static unsigned int PerSecond (uint32_t delta, uint32_t usElapsed) {
    return (unsigned int)(((uint64_t)delta * 1000000ULL) / usElapsed);
}

/* The shell's status command: CPU headroom and what the motors are being told. */
static void Heartbeat_LogStatus (void) {

    (void)umsg_control_status_receive (s_Hb.controlSub, &s_Hb.control, 0);
    (void)umsg_actuator_outputs_receive (s_Hb.actSub, &s_Hb.act, 0);

    LOG_INFO ("Status: idle=%u%% (last beat) | motors=%s cmd=%u %u permille servo=%u %u us sat=0x%x",
              s_Hb.idlePct,
              s_MotorStateName[s_Hb.control.motor_state],
              (unsigned int)(s_Hb.act.motor[0] * 1000.0F),
              (unsigned int)(s_Hb.act.motor[1] * 1000.0F),
              (unsigned int)s_Hb.act.servo_us[0],
              (unsigned int)s_Hb.act.servo_us[1],
              (unsigned int)s_Hb.act.saturation);
}

void Heartbeat_Task (void* args) {

    (void)args;

    s_Hb.attSub     = umsg_nav_attitude_subscribe (1, 1);
    s_Hb.posSub     = umsg_nav_position_subscribe (1, 1);
    s_Hb.missionSub = umsg_mission_state_subscribe (1, 1);
    s_Hb.gpsSub     = umsg_sensors_gps_subscribe (1, 1);
    s_Hb.rcSub      = umsg_rc_manual_subscribe (1, 1);
    s_Hb.controlSub = umsg_control_status_subscribe (1, 1);
    s_Hb.actSub     = umsg_actuator_outputs_subscribe (1, 1);
    s_Hb.statusSub  = umsg_status_request_subscribe (1, 1);

    for (uint32_t i = 0; i < RATE_COUNT; ++i) {
        s_Hb.prevCount[i] = s_TopicCount[i]();
    }
    s_Hb.prevIdleUs = ulTaskGetIdleRunTimeCounter ();
    s_Hb.usPrev     = GetMicroseconds ();

    TickType_t nextBeat = xTaskGetTickCount () + pdMS_TO_TICKS (HEARTBEAT_PERIOD_MS);
    while (1) {
        /* Wait for the next beat, answering status requests in the meantime.
         * The difference is signed so a beat that is already due waits 0. */
        int32_t const         ticksLeft = (int32_t)(nextBeat - xTaskGetTickCount ());
        umsg_status_request_t req;
        if (umsg_status_request_receive (s_Hb.statusSub, &req, (ticksLeft > 0) ? (uint32_t)ticksLeft : 0U)) {
            Heartbeat_LogStatus ();
            continue;
        }
        nextBeat += pdMS_TO_TICKS (HEARTBEAT_PERIOD_MS);

        uint32_t const usNow     = GetMicroseconds ();
        uint32_t const usElapsed = usNow - s_Hb.usPrev;
        s_Hb.usPrev              = usNow;

        unsigned int hz[RATE_COUNT];
        for (uint32_t i = 0; i < RATE_COUNT; ++i) {
            uint32_t const count = s_TopicCount[i]();
            hz[i]                = PerSecond (count - s_Hb.prevCount[i], usElapsed);
            s_Hb.prevCount[i]    = count;
        }

        /* Timeout 0. With no new message the last one is kept, and the 0 Hz
         * above already says it is stale. */
        (void)umsg_nav_attitude_receive (s_Hb.attSub, &s_Hb.att, 0);
        (void)umsg_nav_position_receive (s_Hb.posSub, &s_Hb.pos, 0);
        (void)umsg_mission_state_receive (s_Hb.missionSub, &s_Hb.mission, 0);
        (void)umsg_sensors_gps_receive (s_Hb.gpsSub, &s_Hb.gps, 0);
        (void)umsg_rc_manual_receive (s_Hb.rcSub, &s_Hb.rc, 0);
        (void)umsg_control_status_receive (s_Hb.controlSub, &s_Hb.control, 0);
        (void)umsg_actuator_outputs_receive (s_Hb.actSub, &s_Hb.act, 0);

        unsigned int const motorWr = PerSecond (s_Hb.control.motor_writes - s_Hb.prevMotorWrites, usElapsed);
        unsigned int const servoWr = PerSecond (s_Hb.control.servo_writes - s_Hb.prevServoWrites, usElapsed);
        s_Hb.prevMotorWrites       = s_Hb.control.motor_writes;
        s_Hb.prevServoWrites       = s_Hb.control.servo_writes;

        /* The idle task's share of the time: the headroom left after every task. */
        uint32_t const idleUs = ulTaskGetIdleRunTimeCounter ();
        s_Hb.idlePct          = (unsigned int)(((uint64_t)(idleUs - s_Hb.prevIdleUs) * 100ULL) / usElapsed);
        s_Hb.prevIdleUs       = idleUs;

        LOG_INFO (
        "HB up=%us heap=%u idle=%u%% armed=%u mode=%u nav_valid=0x%x | hz imu=%u mag=%u baro=%u gps=%u "
        "rc=%u nav=%u pos=%u guid=%u mis=%u ctl=%u | gps fix=%u sats=%u | rc link=%u | ctl init=0x%x "
        "motors=%s mot_wr=%u srv_wr=%u sat=0x%x",
        (unsigned int)(xTaskGetTickCount () / configTICK_RATE_HZ),
        (unsigned int)xPortGetFreeHeapSize (),
        s_Hb.idlePct,
        (unsigned int)s_Hb.mission.armed,
        (unsigned int)s_Hb.mission.mode,
        (unsigned int)(s_Hb.att.valid | s_Hb.pos.valid),
        hz[RATE_IMU],
        hz[RATE_MAG],
        hz[RATE_BARO],
        hz[RATE_GPS],
        hz[RATE_RC],
        hz[RATE_NAV],
        hz[RATE_NAV_POS],
        hz[RATE_GUIDANCE],
        hz[RATE_MISSION],
        hz[RATE_CONTROL],
        (unsigned int)s_Hb.gps.fix_type,
        (unsigned int)s_Hb.gps.sats,
        (unsigned int)s_Hb.rc.link_ok,
        (unsigned int)s_Hb.control.init_ok,
        s_MotorStateName[s_Hb.control.motor_state],
        motorWr,
        servoWr,
        (unsigned int)s_Hb.act.saturation);
    }
}
