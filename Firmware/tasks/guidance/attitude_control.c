#include "tasks/guidance/attitude_control.h"

#include "target.h"

#include "common/maths.h"

#include <math.h>

static Vec4f Quat_Mul (Vec4f a, Vec4f b) {

    Vec4f r;
    r.q1 = (a.q1 * b.q1) - (a.q2 * b.q2) - (a.q3 * b.q3) - (a.q4 * b.q4);
    r.q2 = (a.q1 * b.q2) + (a.q2 * b.q1) + (a.q3 * b.q4) - (a.q4 * b.q3);
    r.q3 = (a.q1 * b.q3) - (a.q2 * b.q4) + (a.q3 * b.q1) + (a.q4 * b.q2);
    r.q4 = (a.q1 * b.q4) + (a.q2 * b.q3) - (a.q3 * b.q2) + (a.q4 * b.q1);
    return r;
}

static Vec4f Quat_Conj (Vec4f q) {

    Vec4f r = { .q1 = q.q1, .q2 = -q.q2, .q3 = -q.q3, .q4 = -q.q4 };
    return r;
}

// The body's down axis expressed in NED: the third column of the body->NED matrix.
static Vec3f Quat_BodyZInNed (Vec4f q) {

    Vec3f v;
    v.x = 2.0F * ((q.q2 * q.q4) + (q.q1 * q.q3));
    v.y = 2.0F * ((q.q3 * q.q4) - (q.q1 * q.q2));
    v.z = 1.0F - (2.0F * ((q.q2 * q.q2) + (q.q3 * q.q3)));
    return v;
}

/*
 * Heading is corrected with less urgency than tilt. ATTITUDE_YAW_WEIGHT is the
 * fraction of the heading error kept when the target is built, and
 * ATTITUDE_YAW_GAIN divides that fraction back out, so a small heading error
 * still gets exactly CFG_ANGLE_YAW_P. The weight only matters when tilt and
 * heading are both far off: then the correction goes to tilt first.
 * Same construction as PX4's AttitudeControl::setProportionalGain.
 */
#define ATTITUDE_YAW_WEIGHT                                                                        \
    clipf32 ((2.0F * CFG_ANGLE_YAW_P) / (CFG_ANGLE_ROLL_P + CFG_ANGLE_PITCH_P), 0.0F, 1.0F)
#define ATTITUDE_YAW_GAIN (CFG_ANGLE_YAW_P / ATTITUDE_YAW_WEIGHT)

void AttitudeControl_Update (umsg_attitude_setpoint_t const* pSp,
                             umsg_nav_attitude_t const* pAtt,
                             umsg_rate_setpoint_t* pOut) {

    Vec4f qd = { .q1 = pSp->quat[0], .q2 = pSp->quat[1], .q3 = pSp->quat[2], .q4 = pSp->quat[3] };
    pOut->thrust = pSp->thrust;
    pOut->landed = pSp->landed;

    if ((pAtt->valid & NAV_VALID_ATTITUDE) == 0U) {
        /* Without an attitude estimate there is no error to correct, so fly
         * the stick as a rate command instead (full stick angle = full rate).
         * That is harder to fly, but holding an attitude against a stale
         * estimate would command one the vehicle is not in. The setpoint's yaw
         * is a heading, not a stick position, so only roll and pitch are used. */
        Vec3f cmdDeg;
        Quat_ToEulerDeg (&qd, &cmdDeg);
        float const angleToRate = ATTITUDE_MAX_RATE_RAD_S / DEG2RAD (CFG_ANGLE_MAX_DEG);
        pOut->xyz_rads[0] = DEG2RAD (cmdDeg.roll) * angleToRate;
        pOut->xyz_rads[1] = DEG2RAD (cmdDeg.pitch) * angleToRate;
        pOut->xyz_rads[2] = pSp->yaw_rate_rads;
        return;
    }

    Vec4f q = { .q1 = pAtt->quat[0], .q2 = pAtt->quat[1], .q3 = pAtt->quat[2], .q4 = pAtt->quat[3] };

    /*
     * Tilt first, heading second (Brescianini, Hehn and D'Andrea 2013, as in
     * PX4's AttitudeControl). This airframe yaws by tilting its rotors in
     * opposite directions, which is much weaker than roll and pitch and uses
     * the same servos as pitch. When tilt and heading are both wrong,
     * levelling must not lose authority to turning.
     *
     * qdRed points the thrust axis where the setpoint wants it, using the
     * smallest rotation from the current attitude and leaving heading alone.
     * That rotation is the shortest arc from the current body z to the desired
     * one. It is expressed in NED, so it multiplies q from the left.
     */
    Vec3f ez  = Quat_BodyZInNed (q);
    Vec3f ezd = Quat_BodyZInNed (qd);
    float dot = (ez.x * ezd.x) + (ez.y * ezd.y) + (ez.z * ezd.z);
    Vec4f qdRed;
    if (dot < (-1.0F + 1e-5F)) {
        /* The thrust axes point in opposite directions, so there is no single
         * shortest arc. Use the full setpoint rather than pick an arbitrary axis. */
        qdRed = qd;
    } else {
        Vec4f arc = { .q1 = 1.0F + dot,
                      .q2 = (ez.y * ezd.z) - (ez.z * ezd.y),
                      .q3 = (ez.z * ezd.x) - (ez.x * ezd.z),
                      .q4 = (ez.x * ezd.y) - (ez.y * ezd.x) };
        float n = sqrtf ((arc.q1 * arc.q1) + (arc.q2 * arc.q2) + (arc.q3 * arc.q3) + (arc.q4 * arc.q4));
        arc.q1 /= n;
        arc.q2 /= n;
        arc.q3 /= n;
        arc.q4 /= n;
        qdRed = Quat_Mul (arc, q);
    }

    /* Once the thrust axis matches, what remains is a rotation about that
     * axis: the heading error. Keep only ATTITUDE_YAW_WEIGHT of it. */
    Vec4f qMix = Quat_Mul (Quat_Conj (qdRed), qd);
    if (qMix.q1 < 0.0F) {
        qMix.q1 = -qMix.q1;
        qMix.q4 = -qMix.q4;
    }
    float w   = clipf32 (qMix.q1, -1.0F, 1.0F);
    float z   = clipf32 (qMix.q4, -1.0F, 1.0F);
    Vec4f yaw = { .q1 = cosf (ATTITUDE_YAW_WEIGHT * acosf (w)), .q2 = 0.0F, .q3 = 0.0F,
                  .q4 = sinf (ATTITUDE_YAW_WEIGHT * asinf (z)) };
    qd        = Quat_Mul (qdRed, yaw);

    /* The error in the body frame, in radians: twice the vector part of the
     * error quaternion, sign-flipped if needed so it goes the short way round. */
    Vec4f qe = Quat_Mul (Quat_Conj (q), qd);
    float s  = (qe.q1 < 0.0F) ? -2.0F : 2.0F;

    /*
     * The gains are in 1/s, so an error in radians becomes a rate in rad/s.
     * With the stick centred the vehicle holds level at the heading where the
     * stick was released; it does not merely stop rotating.
     *
     * During a commanded turn the heading target moves at yaw_rate_rads, so
     * that rate is added directly (feedforward), rotated from NED into the
     * body frame with the bottom row of the body->NED matrix. Without it the
     * heading would trail every turn by yaw_rate_rads / CFG_ANGLE_YAW_P radians.
     */
    float ff = pSp->yaw_rate_rads;
    float dx = 2.0F * ((q.q2 * q.q4) - (q.q1 * q.q3));
    float dy = 2.0F * ((q.q3 * q.q4) + (q.q1 * q.q2));
    float dz = 1.0F - (2.0F * ((q.q2 * q.q2) + (q.q3 * q.q3)));

    pOut->xyz_rads[0] = clipf32 ((CFG_ANGLE_ROLL_P * s * qe.q2) + (dx * ff),
                                 -ATTITUDE_MAX_RATE_RAD_S, ATTITUDE_MAX_RATE_RAD_S);
    pOut->xyz_rads[1] = clipf32 ((CFG_ANGLE_PITCH_P * s * qe.q3) + (dy * ff),
                                 -ATTITUDE_MAX_RATE_RAD_S, ATTITUDE_MAX_RATE_RAD_S);
    pOut->xyz_rads[2] = clipf32 ((ATTITUDE_YAW_GAIN * s * qe.q4) + (dz * ff),
                                 -ATTITUDE_MAX_RATE_RAD_S, ATTITUDE_MAX_RATE_RAD_S);
}
