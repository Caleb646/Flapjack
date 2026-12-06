#include "tasks/guidance/guidance.h"
#include "tasks/guidance/altitude_control.h"
#include "tasks/guidance/attitude_control.h"

#include "common/maths.h"
#include "core/core.h"

#include "umsg_attitude.h"
#include "umsg_mission.h"
#include "umsg_nav.h"
#include "umsg_rate.h"
#include "umsg_rc.h"
#include "umsg_tune.h"

#include "FreeRTOS.h"

/* Same bounds control uses on its own dt, and for the same reason: this
 * task is paced by nav, so a drained burst gives 0 and a stall gives an
 * arbitrarily long interval. Neither should scale the target walk or the
 * throttle PID. */
#define GUIDANCE_DT_MIN_S 0.0005f
#define GUIDANCE_DT_MAX_S 0.02f

typedef struct {
    umsg_sub_handle_t    nav_sub;
    umsg_sub_handle_t    mission_sub;
    umsg_sub_handle_t    rc_sub;
    umsg_sub_handle_t    tune_sub;
    umsg_mission_state_t mission;
    umsg_rc_manual_t     rc;
    uint32_t             usLastUpdateTime;
} Guidance_t;

static Guidance_t s_Guidance;


eSTATUS_t Guidance_Init(void) {
    s_Guidance.nav_sub     = umsg_nav_state_subscribe(1, 4);
    s_Guidance.mission_sub = umsg_mission_state_subscribe(1, 1);
    s_Guidance.rc_sub      = umsg_rc_manual_subscribe(1, 1);
    s_Guidance.tune_sub    = umsg_tune_pid_subscribe(1, 1);
    s_Guidance.usLastUpdateTime = GetMicroseconds();
    return AltitudeControl_Init();
}

/*
 * One iteration of the cascade above the rate loop: the altitude controller
 * turns sticks and altitude into an attitude setpoint, and the attitude
 * controller turns that into the rate setpoint Control closes on. Both run
 * here, once per nav sample, so the handoff between them is a local rather
 * than a queue; attitude.setpoint is still published, as the boundary a
 * position loop or telemetry would use.
 */
eSTATUS_t Guidance_Update(void) {
    umsg_nav_state_t nav;
    if (!umsg_nav_state_receive(s_Guidance.nav_sub, &nav, portMAX_DELAY)) {
        return eSTATUS_FAILURE;
    }

    // Latest-value caches: mission and RC publish slower than nav drives this
    // task, and receive() consumes, so keep the last value between messages.
    umsg_mission_state_receive(s_Guidance.mission_sub, &s_Guidance.mission, 0);
    umsg_rc_manual_receive(s_Guidance.rc_sub, &s_Guidance.rc, 0);

    umsg_tune_pid_t tune;
    if (umsg_tune_pid_receive(s_Guidance.tune_sub, &tune, 0)) {
        AltitudeControl_Tune(&tune);
    }

    uint32_t usNow = GetMicroseconds();
    float dt = (float)(usNow - s_Guidance.usLastUpdateTime) / 1000000.0f;
    s_Guidance.usLastUpdateTime = usNow;
    dt = clipf32(dt, GUIDANCE_DT_MIN_S, GUIDANCE_DT_MAX_S);

    umsg_attitude_setpoint_t attSp = { 0 };
    AltitudeControl_Update(&nav, &s_Guidance.rc, s_Guidance.mission.armed != 0U, dt, &attSp);

    umsg_rate_setpoint_t rateSp = { 0 };
    AttitudeControl_Update(&attSp, &nav, &rateSp);

    umsg_attitude_setpoint_publish(&attSp);
    umsg_rate_setpoint_publish(&rateSp);
    return eSTATUS_SUCCESS;
}

void Guidance_Task(void* args) {
    (void)args;
    Guidance_Init();
    while (1) {
        Guidance_Update();
    }
}
