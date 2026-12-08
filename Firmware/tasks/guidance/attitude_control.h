#ifndef GUIDANCE_ATTITUDE_CONTROL_H
#define GUIDANCE_ATTITUDE_CONTROL_H

#include "umsg_attitude.h"
#include "umsg_nav.h"
#include "umsg_rate.h"

/* Full-scale body rate in rad/s. It is the most that either the attitude loop
 * or the yaw stick may ask of the rate loop, which was tuned to this range. */
#define ATTITUDE_MAX_RATE_RAD_S 3.14159265F

/*
 * The attitude loop. It turns the quaternion error between nav.attitude and
 * the setpoint into a body-rate setpoint, correcting tilt before heading. The
 * heading target's rate is fed forward, and thrust passes straight through. It
 * sits between the altitude controller, which produces the attitude setpoint,
 * and the rate loop in Control, which closes on the rate setpoint.
 */
void AttitudeControl_Update (umsg_attitude_setpoint_t const* pSp,
                             umsg_nav_attitude_t const* pAtt,
                             umsg_rate_setpoint_t* pOut);

#endif // GUIDANCE_ATTITUDE_CONTROL_H
