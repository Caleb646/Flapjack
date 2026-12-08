#include "tasks/guidance/altitude_control.h"
#include "tasks/guidance/attitude_control.h"

#include "target.h"

#include "common/maths.h"
#include "common/pid.h"

#include <math.h>

typedef struct {
    /* Only the throttle axis is used. Pid_Init is the one place an axis is
     * built, D filter included, so this takes a whole Pid_t rather than
     * assembling a lone axis by hand. */
    Pid_t pid;
    /* Metres above the nav datum. It is kept across iterations and re-captured
     * on every entry into altitude hold. */
    float altTarget;
    bool  altHoldActive;
    /* Whether altitude hold was active on the previous ARMED iteration, so that
     * arming or regaining the estimate counts as an entry and resets the
     * integrator. */
    bool  prevAltHold;
    /* The heading target the yaw stick moves, in radians in (-pi, pi]. It
     * follows the vehicle while disarmed, so arming holds the heading the
     * vehicle is sitting at. */
    float yawTarget;
    /*
     * True on the gear, from arming until the vehicle has climbed
     * CFG_TAKEOFF_ALT_M above groundAlt (the altitude captured at arming). Only
     * takeoff is detected. A touchdown detector could misread a low-thrust
     * descent and drop every integrator mid-air, and disarming already resets
     * them after a landing.
     */
    bool  landed;
    float groundAlt;
} AltitudeControl_t;

static AltitudeControl_t s_Alt;

eSTATUS_t AltitudeControl_Init (void) {
    s_Alt.altTarget     = 0.0F;
    s_Alt.altHoldActive = false;
    s_Alt.prevAltHold   = false;
    s_Alt.yawTarget     = 0.0F;
    s_Alt.landed        = true;
    s_Alt.groundAlt     = 0.0F;
    return Pid_Init (&s_Alt.pid);
}

void AltitudeControl_Tune (umsg_tune_pid_t const* pTune) {
    if (pTune->axis != AXIS_IDX_THROTTLE) {
        return;
    }
    PidAxis_t* pAxis = &s_Alt.pid.axes[AXIS_IDX_THROTTLE];
    switch (pTune->gain) {
        case TUNE_PID_GAIN_KP:             pAxis->p = pTune->value; break;
        case TUNE_PID_GAIN_KI:             pAxis->i = pTune->value; break;
        case TUNE_PID_GAIN_KD:             pAxis->d = pTune->value; break;
        case TUNE_PID_GAIN_INTEGRAL_LIMIT: pAxis->integralLimit = pTune->value; break;
        default: break;
    }
}

static float AltitudeControl_WrapPi (float a) {
    while (a > 3.14159265F) {
        a -= 6.28318531F;
    }
    while (a <= -3.14159265F) {
        a += 6.28318531F;
    }
    return a;
}

/*
 * Returns the thrust that holds s_Alt.altTarget: the hover feedforward plus a
 * trim from the throttle PID, damped on climb-rate error and scaled up for
 * tilt. climbRate is the rate the target is moving at this iteration.
 */
static float AltitudeControl_HoldThrust (umsg_nav_position_t const* pPos, umsg_nav_attitude_t const* pAtt,
                                         float climbRate, float dt) {

    float alt = -pPos->pos_ned[2];   // NED, down positive
    float vz  = -pPos->vel_ned[2];   // climb rate, up positive
    float trim = Pid_UpdateAxis (&s_Alt.pid.axes[AXIS_IDX_THROTTLE], alt, s_Alt.altTarget, dt);

    /*
     * Vertical damping acts on the climb-rate ERROR rather than on vz itself.
     * It lives outside the PID because it comes from a different (and far
     * cleaner) estimate than the one the PID closes on; see
     * CFG_ALT_HOLD_VZ_DAMPING.
     *
     * Subtracting the COMMANDED rate is what keeps this a damper rather than a
     * brake. Against raw vz it opposed the climb the pilot had just asked for.
     * At the full 1 m/s stick the term contributed -0.5 of throttle, which P
     * and I then had to win back. The vehicle settled ~0.4 m under the target
     * with the integrator pinned at CFG_PID_INTEGRAL_LIMIT for the whole climb,
     * and it ballooned when the stick centred, because the pinned integrator
     * was left with nothing to cancel. Now the term is zero in a climb that
     * tracks the command. It only fights the part of vz the pilot did not ask
     * for, and it carries the climb-rate feedforward for free.
     *
     * That depends on climbRate being exactly d(altTarget)/dt. It is, because
     * the caller moves the target by climbRate * dt in the same iteration.
     */
    trim -= CFG_ALT_HOLD_VZ_DAMPING * (vz - climbRate);

    /*
     * Tilt compensation. Lift is the VERTICAL component of thrust, so a banked
     * or pitched airframe loses lift as cos(tilt): 13% at the 30 deg angle
     * limit (see CFG_ANGLE_MAX_DEG). Without this the integrator has to
     * discover that deficit and cancel it, and it has only
     * CFG_PID_INTEGRAL_LIMIT (0.3) of authority to do it with.
     *
     * cosTilt is the bottom-right element of the body->NED rotation, the same
     * row Nav_VerticalAccelUp uses. The point is to scale the WHOLE command,
     * feedforward included, not just the trim: it is the hover thrust that
     * tilting projects away.
     *
     * It is floored at 0.5 (60 deg, a 2x boost) so an extreme attitude cannot
     * ask for unbounded throttle. The test is written as !(x > 0.5) rather than
     * (x < 0.5) so a NaN quaternion hits the floor instead of propagating. This
     * is the same idiom as the dt guard in pid.c.
     *
     * This is NOT the same as the mixer's ABS(pitch) collective term, which
     * gives back lift lost to ROTOR tilt relative to the airframe. This covers
     * the bank of the airframe itself.
     */
    float q2      = pAtt->quat[1];
    float q3      = pAtt->quat[2];
    float cosTilt = 1.0F - (2.0F * ((q2 * q2) + (q3 * q3)));
    if (!(cosTilt > 0.5F)) {
        cosTilt = 0.5F;
    }

    return clipf32 ((CFG_HOVER_THROTTLE + trim) / cosTilt, 0.0F, 1.0F);
}

void AltitudeControl_Update (umsg_nav_position_t const* pPos, umsg_nav_attitude_t const* pAtt,
                             umsg_rc_manual_t const* pRc, bool armed, float dt,
                             umsg_attitude_setpoint_t* pOut) {

    float rollCmdDeg  = pRc->roll  * CFG_ANGLE_MAX_DEG;
    float pitchCmdDeg = pRc->pitch * CFG_ANGLE_MAX_DEG;

    /* Bound the pair as a VECTOR, not per axis. Clipping each one separately
     * rotates the commanded direction (the same argument Mixer_MixMotors makes
     * for the motor pair). On the diagonal the two sticks together would also
     * reach 42 deg, which is not the limit CFG_ANGLE_MAX_DEG sets. */
    float magDeg = sqrtf ((rollCmdDeg * rollCmdDeg) + (pitchCmdDeg * pitchCmdDeg));
    if (magDeg > CFG_ANGLE_MAX_DEG) {
        float scale = CFG_ANGLE_MAX_DEG / magDeg;
        rollCmdDeg  *= scale;
        pitchCmdDeg *= scale;
    }
    /*
     * Heading hold. The yaw stick walks the target at up to full-scale rate and
     * a centred stick holds it, so heading no longer drifts at whatever rate the
     * rate loop leaves uncorrected (gyro bias, KnownIssues §1.23).
     *
     * The target may lead the vehicle by at most CFG_YAW_MAX_LEAD_DEG. Yaw is
     * this airframe's weakest axis, and a target walking away from a vehicle
     * that cannot follow would keep it turning long after the stick centred.
     */
    float yawRate = pRc->yaw * ATTITUDE_MAX_RATE_RAD_S;
    Vec4f q       = { .q1 = pAtt->quat[0], .q2 = pAtt->quat[1], .q3 = pAtt->quat[2], .q4 = pAtt->quat[3] };
    Vec3f eulerDeg;
    Quat_ToEulerDeg (&q, &eulerDeg);
    float yaw = DEG2RAD (eulerDeg.yaw);
    if (!armed || ((pAtt->valid & NAV_VALID_ATTITUDE) == 0U)) {
        s_Alt.yawTarget = yaw;
    } else {
        float lead = AltitudeControl_WrapPi ((s_Alt.yawTarget + (yawRate * dt)) - yaw);
        lead       = clipf32 (lead, -DEG2RAD (CFG_YAW_MAX_LEAD_DEG), DEG2RAD (CFG_YAW_MAX_LEAD_DEG));
        s_Alt.yawTarget = AltitudeControl_WrapPi (yaw + lead);
    }

    Vec4f qd = Quat_FromEulerRad (DEG2RAD (rollCmdDeg), DEG2RAD (pitchCmdDeg), s_Alt.yawTarget);
    pOut->quat[0]       = qd.q1;
    pOut->quat[1]       = qd.q2;
    pOut->quat[2]       = qd.q3;
    pOut->quat[3]       = qd.q4;
    pOut->yaw_rate_rads = yawRate;

    /*
     * Purely a sensor gate. Without a usable altitude there is nothing to hold,
     * so the throttle stick falls back to PASSTHROUGH: raw stick straight to
     * thrust. A centred stick there is 0.5, which is hover thrust, so the
     * fallback holds rather than drops.
     */
    bool altHold = (pPos->valid & NAV_VALID_BARO_ALT) != 0U;

    if (!altHold) {
        /* No altitude, so no way to see the takeoff: integrate as before
         * rather than hold every integrator for the whole flight. */
        pOut->thrust        = pRc->throttle;
        pOut->landed        = 0U;
        s_Alt.landed        = false;
        s_Alt.altHoldActive = false;
        s_Alt.prevAltHold   = false;
        return;
    }

    float alt = -pPos->pos_ned[2];   // NED, down positive

    /* Capture the target on entry, so the mode holds where the vehicle IS, not
     * wherever a previous engagement left the target.
     *
     * While disarmed, RE-capture it every iteration and do not let the stick
     * move it. Altitude hold is always on (mission.c), so the pre-arm hold sits
     * with the throttle stick at minimum, which is a full-scale DESCENT
     * command. Left to run, it moves the target metres below the ground before
     * the vehicle has even armed, and the first thing the loop does on arming
     * is chase it down. */
    if (!s_Alt.altHoldActive || !armed) {
        s_Alt.altTarget     = alt;
        s_Alt.altHoldActive = true;
    }

    /*
     * While disarmed, the throttle PID is held reset, so it never integrates an error
     * the vehicle cannot answer. Entering hold while armed starts it clean too:
     * a stale integrator carries in the wind-up from the last engagement and
     * spends the first second of the hold unwinding it.
     */
    if (!armed) {
        Pid_ResetAxis (&s_Alt.pid.axes[AXIS_IDX_THROTTLE]);
        s_Alt.prevAltHold = false;
        s_Alt.landed      = true;
        s_Alt.groundAlt   = alt;
        pOut->thrust      = 0.0F;
        pOut->landed      = 1U;
        return;
    }
    if (!s_Alt.prevAltHold) {
        Pid_ResetAxis (&s_Alt.pid.axes[AXIS_IDX_THROTTLE]);
    }
    s_Alt.prevAltHold = true;

    /* The stick commands a climb RATE. Centre holds, and the target only moves
     * while the pilot is asking for it. */
    float climbCmd = (pRc->throttle - 0.5F) * 2.0F;   // -1..+1 about centre
    if ((climbCmd > -CFG_ALT_HOLD_STICK_DEADBAND) && (climbCmd < CFG_ALT_HOLD_STICK_DEADBAND)) {
        climbCmd = 0.0F;
    }
    float climbRate = climbCmd * CFG_ALT_HOLD_CLIMB_RATE_MPS;

    if (s_Alt.landed && ((alt - s_Alt.groundAlt) >= CFG_TAKEOFF_ALT_M)) {
        s_Alt.landed = false;
        LOG_INFO ("Guidance: airborne");
    }
    s_Alt.altTarget += climbRate * dt;

    /*
     * On the gear with the target at the ground, the pilot has not asked for
     * height, so thrust idles. Holding there instead leaves the hover
     * feedforward uncorrected, since the integrator is frozen: in the SIL it
     * floated the vehicle 0.3 m off its gear, below CFG_TAKEOFF_ALT_M, flying
     * while still "landed". Pinning the target here also stops stick-down from
     * walking it under the ground for the takeoff to climb back out of.
     */
    if (s_Alt.landed && (s_Alt.altTarget <= s_Alt.groundAlt)) {
        s_Alt.altTarget = s_Alt.groundAlt;
        Pid_ResetAxis (&s_Alt.pid.axes[AXIS_IDX_THROTTLE]);
        pOut->thrust = 0.0F;
        pOut->landed = 1U;
        return;
    }

    /* Setting both limits freezes the integrator, which arming left at zero.
     * P, the damping and the feedforward still lift the vehicle off. */
    s_Alt.pid.axes[AXIS_IDX_THROTTLE].limitHigh = s_Alt.landed;
    s_Alt.pid.axes[AXIS_IDX_THROTTLE].limitLow  = s_Alt.landed;

    pOut->thrust = AltitudeControl_HoldThrust (pPos, pAtt, climbRate, dt);
    pOut->landed = s_Alt.landed ? 1U : 0U;
}
