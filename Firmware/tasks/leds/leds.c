#include "tasks/leds/leds.h"

#include "core/core.h"

#include "devices/baro.h"
#include "devices/imu.h"
#include "devices/led.h"
#include "devices/mag.h"

#include "umsg_mission.h"
#include "umsg_nav.h"
#include "umsg_power.h"
#include "umsg_rc.h"
#include "umsg_sensors.h"

#include "FreeRTOS.h"
#include "task.h"

#include <stdbool.h>
#include <stdint.h>

/*
 * The status LEDs, one question each:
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
 * That is why it is a task of its own rather than part of the gcs: a frozen
 * pattern means only that.
 */
#define LED_PERIOD_MS     125U
/* LED steps per sensor-liveness window: a sensor is dead if its topic gained
 * nothing in this long. 1 s is many samples even for the 50 Hz baro. */
#define LED_SENSOR_WINDOW 8U

typedef struct {
    uint32_t (*Count) (void);      // the topic's publish counter
    uint32_t (*Declared) (void);   // how many of the part the board declares
} LedSensor_t;

static LedSensor_t const s_sensors[] = {
    { umsg_sensors_imu_count, Imu_Count },
    { umsg_sensors_mag_count, Mag_Count },
    { umsg_sensors_baro_count, Baro_Count },
};
#define LEDS_NUM_SENSORS (sizeof (s_sensors) / sizeof (s_sensors[0]))

typedef struct {
    umsg_sub_handle_t    posSub;
    umsg_sub_handle_t    missionSub;
    umsg_sub_handle_t    gpsSub;
    umsg_sub_handle_t    rcSub;
    umsg_sub_handle_t    powerSub;
    umsg_nav_position_t  pos;
    umsg_mission_state_t mission;
    umsg_sensors_gps_t   gps;
    umsg_rc_manual_t     rc;
    umsg_power_battery_t power;
    uint32_t             prevCount[LEDS_NUM_SENSORS];
    uint32_t             step;
    bool                 sensorsAlive;
} Leds_t;

/* Static rather than on the stack: the message copies alone are ~150 B. */
static Leds_t s_Leds;

/* On for the first halfPeriod steps of every 2 * halfPeriod. */
static bool Leds_Blink (uint32_t halfPeriod) {

    return ((s_Leds.step / halfPeriod) & 1U) == 0U;
}

/* True if every sensor the board declares published in the last window. */
static bool Leds_SensorsAlive (void) {

    bool alive = true;
    for (uint32_t i = 0; i < LEDS_NUM_SENSORS; ++i) {
        uint32_t const count = s_sensors[i].Count ();
        if ((s_sensors[i].Declared () > 0U) && (count == s_Leds.prevCount[i])) {
            alive = false;
        }
        s_Leds.prevCount[i] = count;
    }
    return alive;
}

static void Leds_Update (void) {

    /* Timeout 0: with no new message the last one is kept. */
    (void)umsg_nav_position_receive (s_Leds.posSub, &s_Leds.pos, 0);
    (void)umsg_mission_state_receive (s_Leds.missionSub, &s_Leds.mission, 0);
    (void)umsg_sensors_gps_receive (s_Leds.gpsSub, &s_Leds.gps, 0);
    (void)umsg_rc_manual_receive (s_Leds.rcSub, &s_Leds.rc, 0);
    (void)umsg_power_battery_receive (s_Leds.powerSub, &s_Leds.power, 0);

    s_Leds.step++;
    if ((s_Leds.step % LED_SENSOR_WINDOW) == 0U) {
        s_Leds.sensorsAlive = Leds_SensorsAlive ();
    }

    bool green = Leds_Blink (4U);
    if (s_Leds.mission.armed != 0U) {
        green = true;
    } else if (s_Leds.mission.arm_ready != 0U) {
        green = Leds_Blink (1U);
    }
    Led_Set (eLED_GREEN, green);

    bool blue = false;
    if ((s_Leds.pos.valid & NAV_VALID_POSITION) != 0U) {
        blue = true;
    } else if (s_Leds.gps.fix_type != 0U) {
        blue = Leds_Blink (4U);
    }
    Led_Set (eLED_BLUE, blue);

    bool red = false;
    if (CriticalErrorRecorded ()) {
        red = true;
    } else if (!s_Leds.sensorsAlive || (s_Leds.rc.link_ok == 0U) || (s_Leds.power.ext5v_fault != 0U)) {
        red = Leds_Blink (2U);
    }
    Led_Set (eLED_RED, red);
}

void Leds_Task (void* args) {

    (void)args;

    s_Leds.posSub     = umsg_nav_position_subscribe (1, 1);
    s_Leds.missionSub = umsg_mission_state_subscribe (1, 1);
    s_Leds.gpsSub     = umsg_sensors_gps_subscribe (1, 1);
    s_Leds.rcSub      = umsg_rc_manual_subscribe (1, 1);
    s_Leds.powerSub   = umsg_power_battery_subscribe (1, 1);

    s_Leds.sensorsAlive = true;
    for (uint32_t i = 0; i < LEDS_NUM_SENSORS; ++i) {
        s_Leds.prevCount[i] = s_sensors[i].Count ();
    }

    TickType_t wake = xTaskGetTickCount ();
    for (;;) {
        vTaskDelayUntil (&wake, pdMS_TO_TICKS (LED_PERIOD_MS));
        Leds_Update ();
    }
}
