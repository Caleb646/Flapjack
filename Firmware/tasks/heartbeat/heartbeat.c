#include "tasks/heartbeat/heartbeat.h"

#include "core/core.h"

#include "devices/baro.h"
#include "devices/imu.h"
#include "devices/led.h"
#include "devices/mag.h"

#include "umsg_control.h"
#include "umsg_mission.h"
#include "umsg_actuator.h"
#include "umsg_nav.h"
#include "umsg_power.h"
#include "umsg_rate.h"
#include "umsg_rc.h"
#include "umsg_sensors.h"
#include "umsg_status.h"

#include "FreeRTOS.h"
#include "task.h"

#include <stdbool.h>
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

/*
 * The status LEDs, one question each, from the same inputs as the beat:
 *
 *   green  can I arm?        1 Hz blink: not ready | 4 Hz blink: ready | solid: armed
 *   blue   where am I?       off: no GPS fix | 1 Hz blink: a fix Nav does not use
 *                            (2D, or outside its accuracy gate) | solid: position valid
 *   red    is anything wrong? off: no | 2 Hz blink: a sensor stopped publishing, the RC
 *                            link is down, or +5V_EXT is overloaded | solid: the MCU reset
 *                            itself through a critical error or fault since power-on
 *
 * Red blinks briefly at boot while the IMU resets and self-calibrates. A pattern
 * that freezes means this task, the lowest priority, is not getting the CPU.
 */
#define LED_PERIOD_MS       125U
/* LED steps per sensor-liveness window: a sensor is dead if its topic gained
 * nothing in this long. 1 s is many samples even for the 50 Hz baro. */
#define LED_SENSOR_WINDOW   8U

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
    umsg_sub_handle_t     powerSub;
    umsg_nav_attitude_t   att;
    umsg_nav_position_t   pos;
    umsg_mission_state_t  mission;
    umsg_sensors_gps_t    gps;
    umsg_rc_manual_t      rc;
    umsg_control_status_t control;
    umsg_actuator_outputs_t act;
    umsg_power_battery_t  power;
    uint32_t              prevCount[RATE_COUNT];
    uint32_t              prevMotorWrites;
    uint32_t              prevServoWrites;
    uint32_t              prevIdleUs;
    unsigned int          idlePct;
    uint32_t              usPrev;
    uint32_t              ledStep;
    uint32_t              ledPrevCount[RATE_COUNT];
    bool                  sensorsAlive;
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

/* On for the first halfPeriod LED steps of every 2 * halfPeriod. */
static bool Heartbeat_Blink (uint32_t halfPeriod) {

    return ((s_Hb.ledStep / halfPeriod) & 1U) == 0U;
}

/* True if every sensor the board declares published in the last window. */
static bool Heartbeat_SensorsAlive (void) {

    static eRate_t const   rate[]  = { RATE_IMU, RATE_MAG, RATE_BARO };
    static uint32_t (*const declared[]) (void) = { Imu_Count, Mag_Count, Baro_Count };

    bool alive = true;
    for (uint32_t i = 0; i < ARRAY_SIZE (rate); ++i) {
        uint32_t const count = s_TopicCount[rate[i]]();
        if ((declared[i]() > 0U) && (count == s_Hb.ledPrevCount[rate[i]])) {
            alive = false;
        }
        s_Hb.ledPrevCount[rate[i]] = count;
    }
    return alive;
}

static void Heartbeat_UpdateLeds (void) {

    (void)umsg_nav_position_receive (s_Hb.posSub, &s_Hb.pos, 0);
    (void)umsg_mission_state_receive (s_Hb.missionSub, &s_Hb.mission, 0);
    (void)umsg_sensors_gps_receive (s_Hb.gpsSub, &s_Hb.gps, 0);
    (void)umsg_rc_manual_receive (s_Hb.rcSub, &s_Hb.rc, 0);
    (void)umsg_power_battery_receive (s_Hb.powerSub, &s_Hb.power, 0);

    s_Hb.ledStep++;
    if ((s_Hb.ledStep % LED_SENSOR_WINDOW) == 0U) {
        s_Hb.sensorsAlive = Heartbeat_SensorsAlive ();
    }

    bool green = Heartbeat_Blink (4U);
    if (s_Hb.mission.armed != 0U) {
        green = true;
    } else if (s_Hb.mission.arm_ready != 0U) {
        green = Heartbeat_Blink (1U);
    }
    Led_Set (eLED_GREEN, green);

    bool blue = false;
    if ((s_Hb.pos.valid & NAV_VALID_POSITION) != 0U) {
        blue = true;
    } else if (s_Hb.gps.fix_type != 0U) {
        blue = Heartbeat_Blink (4U);
    }
    Led_Set (eLED_BLUE, blue);

    bool red = false;
    if (CriticalErrorRecorded ()) {
        red = true;
    } else if (!s_Hb.sensorsAlive || (s_Hb.rc.link_ok == 0U) || (s_Hb.power.ext5v_fault != 0U)) {
        red = Heartbeat_Blink (2U);
    }
    Led_Set (eLED_RED, red);
}

/* One beat: rates since the last one, and the status line. */
static void Heartbeat_Beat (void) {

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
    (void)umsg_power_battery_receive (s_Hb.powerSub, &s_Hb.power, 0);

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
    "rc=%u nav=%u pos=%u guid=%u mis=%u ctl=%u | gps fix=%u sats=%u | rc link=%u | batt mon=%u present=%u "
    "%umV %dmA ext5v_fault=%u | ctl init=0x%x motors=%s mot_wr=%u srv_wr=%u sat=0x%x",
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
    (unsigned int)s_Hb.power.monitored,
    (unsigned int)s_Hb.power.present,
    (unsigned int)(s_Hb.power.bus_v * 1000.0F),
    (int)(s_Hb.power.current_a * 1000.0F),
    (unsigned int)s_Hb.power.ext5v_fault,
    (unsigned int)s_Hb.control.init_ok,
    s_MotorStateName[s_Hb.control.motor_state],
    motorWr,
    servoWr,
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
    s_Hb.powerSub   = umsg_power_battery_subscribe (1, 1);

    for (uint32_t i = 0; i < RATE_COUNT; ++i) {
        s_Hb.prevCount[i] = s_TopicCount[i]();
    }
    s_Hb.prevIdleUs = ulTaskGetIdleRunTimeCounter ();
    s_Hb.usPrev     = GetMicroseconds ();

    s_Hb.sensorsAlive = true;
    for (uint32_t i = 0; i < RATE_COUNT; ++i) {
        s_Hb.ledPrevCount[i] = s_Hb.prevCount[i];
    }

    TickType_t nextBeat = xTaskGetTickCount () + pdMS_TO_TICKS (HEARTBEAT_PERIOD_MS);
    TickType_t nextLed  = xTaskGetTickCount () + pdMS_TO_TICKS (LED_PERIOD_MS);
    while (1) {
        /* Wait for whichever is due first, answering status requests in the
         * meantime. Differences are signed so one already due waits 0. */
        TickType_t const      next      = ((int32_t)(nextLed - nextBeat) < 0) ? nextLed : nextBeat;
        int32_t const         ticksLeft = (int32_t)(next - xTaskGetTickCount ());
        umsg_status_request_t req;
        if (umsg_status_request_receive (s_Hb.statusSub, &req, (ticksLeft > 0) ? (uint32_t)ticksLeft : 0U)) {
            Heartbeat_LogStatus ();
            continue;
        }

        TickType_t const now = xTaskGetTickCount ();
        if ((int32_t)(now - nextLed) >= 0) {
            nextLed += pdMS_TO_TICKS (LED_PERIOD_MS);
            Heartbeat_UpdateLeds ();
        }
        if ((int32_t)(now - nextBeat) >= 0) {
            nextBeat += pdMS_TO_TICKS (HEARTBEAT_PERIOD_MS);
            Heartbeat_Beat ();
        }
    }
}
