#ifndef GUIDANCE_ALTITUDE_CONTROL_H
#define GUIDANCE_ALTITUDE_CONTROL_H

#include "core/core.h"

#include "umsg_attitude.h"
#include "umsg_nav.h"
#include "umsg_rc.h"
#include "umsg_tune.h"

#include <stdbool.h>

/*
 * The outer loop: sticks and the altitude estimate in, the attitude setpoint
 * out, thrust included. Roll and pitch sticks command an angle, yaw walks a
 * heading target, and throttle a climb rate about an altitude target that the
 * throttle PID holds. A position-hold loop would join here, feeding the same setpoint.
 */
eSTATUS_t AltitudeControl_Init (void);

void AltitudeControl_Update (umsg_nav_position_t const* pPos, umsg_nav_attitude_t const* pAtt,
                             umsg_rc_manual_t const* pRc, bool armed, float dt,
                             umsg_attitude_setpoint_t* pOut);

/* A tune message for the throttle axis, which lives here; Control takes the
 * rate axes. */
void AltitudeControl_Tune (umsg_tune_pid_t const* pTune);

#endif // GUIDANCE_ALTITUDE_CONTROL_H
