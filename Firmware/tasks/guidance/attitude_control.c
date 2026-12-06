#include "tasks/guidance/attitude_control.h"

#include "target.h"

#include "common/maths.h"

void AttitudeControl_Update (umsg_attitude_setpoint_t const* pSp,
                             umsg_nav_state_t const* pNav,
                             umsg_rate_setpoint_t* pOut) {

    /*
     * A P loop on the angle error. Centring the stick therefore means LEVEL
     * rather than "stop rotating", which is what a rate command means, and what
     * used to leave a permanent bank behind every stick input.
     *
     * The gains are 1/s, so the rate comes out in the angle's units: radians
     * in, rad/s out. Nav's euler is degrees, hence the conversion.
     */
    if ((pNav->valid & NAV_VALID_ATTITUDE) != 0U) {
        float rollErr  = pSp->roll_rad  - DEG2RAD (pNav->euler[0]);
        float pitchErr = pSp->pitch_rad - DEG2RAD (pNav->euler[1]);
        pOut->xyz_rads[0] = clipf32 (CFG_ANGLE_ROLL_P * rollErr,
                                     -ATTITUDE_MAX_RATE_RAD_S, ATTITUDE_MAX_RATE_RAD_S);
        pOut->xyz_rads[1] = clipf32 (CFG_ANGLE_PITCH_P * pitchErr,
                                     -ATTITUDE_MAX_RATE_RAD_S, ATTITUDE_MAX_RATE_RAD_S);
    } else {
        /* No attitude estimate, so there is no error to close on. Fall back to
         * the rate command the stick used to mean, full-scale angle mapping to
         * full-scale rate: worse to fly, but it needs no estimate, where
         * holding a bank against a stale euler angle would command one the
         * vehicle is not in. */
        float const angleToRate = ATTITUDE_MAX_RATE_RAD_S / DEG2RAD (CFG_ANGLE_MAX_DEG);
        pOut->xyz_rads[0] = pSp->roll_rad  * angleToRate;
        pOut->xyz_rads[1] = pSp->pitch_rad * angleToRate;
    }

    /* Yaw is still a rate: there is no heading to hold, so heading is wherever
     * the pilot last left it. */
    pOut->xyz_rads[2] = pSp->yaw_rate_rads;
    pOut->thrust      = pSp->thrust;
}
