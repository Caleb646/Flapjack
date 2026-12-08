#include "core/core.h"

#include "tasks/rc/rc.h"

#include "common/maths.h"
#include "drivers/rx/rx.h"

#include "umsg_rc.h"

#include "FreeRTOS.h"
#include "task.h"

/*
 * The RC sensor layer: it polls the receiver and publishes what it is saying.
 *
 * It has the same shape as every other sensor task: Imu_Task and Mag_Task each
 * own their device and publish one topic. The receiver protocol itself stays
 * behind drivers/rx (rx.c and crsf.c), which makes swapping CRSF for another
 * receiver a driver change rather than a task change.
 *
 * This used to be two tasks with a umsg topic between them. That split was
 * left over from how work was divided between the cores: the decode half ran
 * on CM4 and published across shared memory to CM7. Once both moved to CM7 the
 * split only added a second 20 ms polling hop, doubling stick-to-guidance
 * latency for no benefit.
 */

/*
 * The stick mapping, and the only place that knows CRSF microseconds: every
 * consumer reads rc.manual. Pitch is reversed because a radio on default
 * settings sends HIGH for stick forward, which a pilot means as nose down, a
 * negative FRD pitch.
 */
#define RC_STICK_CENTRE_US   1500.0F
#define RC_STICK_HALF_US      500.0F
#define RC_THROTTLE_MIN_US   1000.0F
#define RC_THROTTLE_SPAN_US  1000.0F

/* Arm switch with hysteresis: a switch sitting near mid-travel holds its last
 * position rather than chattering between armed and disarmed. */
#define RC_ARM_SWITCH_ON_US  1750U
#define RC_ARM_SWITCH_OFF_US 1250U

typedef struct {
    uint32_t usLastUpdate;
    bool     armSwitch;
} Rc_t;

static Rc_t s_Rc;

eSTATUS_t Rc_Init(void) {
    s_Rc.usLastUpdate = GetMicroseconds();
    return Rx_Init();
}

eSTATUS_t Rc_Update(void) {
    uint32_t const usNow = GetMicroseconds();

    /* A failure here is the ordinary case, not an error. The receiver is polled
     * faster than whole frames arrive, so most calls find nothing new. Publish
     * regardless. Holding the last sticks and reporting the link state is what
     * lets a lost link be seen downstream, instead of the chain simply going
     * quiet. */
    (void)Rx_Update(usNow, usNow - s_Rc.usLastUpdate);
    s_Rc.usLastUpdate = usNow;

    uint32_t const* ch = Rx_GetChannels();

    uint32_t const aux = ch[RC_CHANNEL_IDX_AUX_1];
    if (aux > RC_ARM_SWITCH_ON_US) {
        s_Rc.armSwitch = true;
    } else if (aux < RC_ARM_SWITCH_OFF_US) {
        s_Rc.armSwitch = false;
    }

    /* link_ok is reported, not acted on: the sticks hold their last values
     * when the link drops, and choosing a failsafe belongs to mission
     * (tasks/mission/mission.c), which does not act on it yet. */
    umsg_rc_manual_t msg = {
        .roll       = clipf32 (((float)ch[RC_CHANNEL_IDX_ROLL] - RC_STICK_CENTRE_US) / RC_STICK_HALF_US, -1.0F, 1.0F),
        .pitch      = clipf32 ((RC_STICK_CENTRE_US - (float)ch[RC_CHANNEL_IDX_PITCH]) / RC_STICK_HALF_US, -1.0F, 1.0F),
        .yaw        = clipf32 (((float)ch[RC_CHANNEL_IDX_YAW] - RC_STICK_CENTRE_US) / RC_STICK_HALF_US, -1.0F, 1.0F),
        .throttle   = clipf32 (((float)ch[RC_CHANNEL_IDX_THROTTLE] - RC_THROTTLE_MIN_US) / RC_THROTTLE_SPAN_US, 0.0F, 1.0F),
        .arm_switch = s_Rc.armSwitch ? 1U : 0U,
        .link_ok    = Rx_IsLinkUp () ? 1U : 0U,
    };
    umsg_rc_manual_publish (&msg);
    return eSTATUS_SUCCESS;
}

void Rc_Task(void* args) {
    (void)args;
    if (STATUS_FAIL(Rc_Init())) {
        LOG_ERROR("RC unavailable; task exiting");
        /* Not vTaskDelete: this build uses heap_1, whose vPortFree asserts, and
         * a failed configASSERT resets the FC into the same failure on every boot. */
        vTaskSuspend(NULL);
        return;
    }
    while (1) {
        Rc_Update();
        /* Rc_Update() never blocks, because a UART ISR feeds the receiver and
         * there is nothing to wait on. Without this delay the task stays
         * permanently ready and starves every task below TASK_PRIORITY_SENSOR_RC. */
        vTaskDelay(pdMS_TO_TICKS(20));   // 50 Hz
    }
}
