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

/* Bounds on the altitude loop's dt, which comes from nav.position timestamps.
 * A Nav stall gives an arbitrarily long interval, and that should not scale
 * the target's movement or the throttle PID. */
#define GUIDANCE_DT_MIN_S 0.0005f
#define GUIDANCE_DT_MAX_S 0.02f

typedef struct {
    umsg_sub_handle_t    att_sub;
    umsg_sub_handle_t    pos_sub;
    umsg_sub_handle_t    mission_sub;
    umsg_sub_handle_t    rc_sub;
    umsg_sub_handle_t    tune_sub;
    umsg_mission_state_t mission;
    umsg_rc_manual_t     rc;
    /* Built by the altitude loop on each nav.position sample and held for the
     * attitude loop's iterations in between. Zero until the first one, which
     * is thrust 0: nav.position starts within 10 ms of the first IMU sample,
     * long before the arming gate can open. */
    umsg_attitude_setpoint_t attSp;
    uint32_t             usLastPosTime;
    bool                 havePos;
} Guidance_t;

static Guidance_t s_Guidance;


eSTATUS_t Guidance_Init(void) {
    s_Guidance.att_sub     = umsg_nav_attitude_subscribe(1, 4);
    s_Guidance.pos_sub     = umsg_nav_position_subscribe(1, 1);
    s_Guidance.mission_sub = umsg_mission_state_subscribe(1, 1);
    s_Guidance.rc_sub      = umsg_rc_manual_subscribe(1, 1);
    s_Guidance.tune_sub    = umsg_tune_pid_subscribe(1, 1);
    return AltitudeControl_Init();
}

/*
 * One iteration of the cascade above the rate loop, on every nav.attitude
 * sample. The altitude controller runs only when a new nav.position has
 * arrived (100 Hz) and turns sticks and altitude into the attitude setpoint;
 * the attitude controller turns the latest setpoint into the rate setpoint
 * Control closes on, at the full attitude rate.
 */
eSTATUS_t Guidance_Update(void) {
    umsg_nav_attitude_t att;
    if (!umsg_nav_attitude_receive(s_Guidance.att_sub, &att, portMAX_DELAY)) {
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

    /* The queue has length 1, so a true return means exactly "a new sample".
     * The altitude loop therefore steps once per position sample, at that
     * sample's dt. */
    umsg_nav_position_t pos;
    if (umsg_nav_position_receive(s_Guidance.pos_sub, &pos, 0)) {
        float dt = s_Guidance.havePos
                       ? (float)(pos.timestamp_us - s_Guidance.usLastPosTime) / 1000000.0f
                       : GUIDANCE_DT_MIN_S;
        s_Guidance.usLastPosTime = pos.timestamp_us;
        s_Guidance.havePos       = true;
        dt = clipf32(dt, GUIDANCE_DT_MIN_S, GUIDANCE_DT_MAX_S);

        AltitudeControl_Update(&pos, &att, &s_Guidance.rc, s_Guidance.mission.armed != 0U, dt,
                               &s_Guidance.attSp);
        umsg_attitude_setpoint_publish(&s_Guidance.attSp);
    }

    umsg_rate_setpoint_t rateSp = { 0 };
    AttitudeControl_Update(&s_Guidance.attSp, &att, &rateSp);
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
