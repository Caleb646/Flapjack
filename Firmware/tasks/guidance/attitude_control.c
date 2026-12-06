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

// Body z (down) expressed in NED: the third column of the body->NED matrix.
static Vec3f Quat_BodyZInNed (Vec4f q) {

    Vec3f v;
    v.x = 2.0F * ((q.q2 * q.q4) + (q.q1 * q.q3));
    v.y = 2.0F * ((q.q3 * q.q4) - (q.q1 * q.q2));
    v.z = 1.0F - (2.0F * ((q.q2 * q.q2) + (q.q3 * q.q3)));
    return v;
}

/*
 * The weight on heading error relative to tilt error, and the yaw gain that
 * restores CFG_ANGLE_YAW_P after it. Same construction as PX4's
 * AttitudeControl::setProportionalGain: a small heading error comes out at
 * exactly CFG_ANGLE_YAW_P, while a large combined error is spent on tilt first.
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
        /* No attitude estimate, so there is no error to close on. Fall back to
         * the rate command the stick used to mean, full-scale angle mapping to
         * full-scale rate: worse to fly, but it needs no estimate, where
         * holding an attitude against a stale one would command one the
         * vehicle is not in. The setpoint's yaw is a heading target, so only
         * its roll and pitch are read back. */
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
     * PX4's AttitudeControl). This airframe yaws through differential rotor
     * tilt, far weaker than the roll and pitch it shares the servos with, so a
     * combined error must not let heading take authority levelling needs.
     *
     * qdRed matches the commanded thrust axis by the smallest rotation from
     * where the vehicle is now: the shortest arc from the current body z to the
     * desired one, applied in NED, so on the left of q.
     */
    Vec3f ez  = Quat_BodyZInNed (q);
    Vec3f ezd = Quat_BodyZInNed (qd);
    float dot = (ez.x * ezd.x) + (ez.y * ezd.y) + (ez.z * ezd.z);
    Vec4f qdRed;
    if (dot < (-1.0F + 1e-5F)) {
        /* Thrust axes opposed: the shortest arc has no unique axis, so take
         * the full setpoint rather than an arbitrary one. */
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

    /* What is left once the thrust axis matches is a pure rotation about it,
     * the heading error. Keep ATTITUDE_YAW_WEIGHT of it. */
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

    /* Body-frame error in radians: twice the vector part of the error
     * quaternion, taken the short way round. */
    Vec4f qe = Quat_Mul (Quat_Conj (q), qd);
    float s  = (qe.q1 < 0.0F) ? -2.0F : 2.0F;

    /*
     * The gains are 1/s, so radians in, rad/s out. A centred stick means level
     * at the heading the stick left, rather than "stop rotating".
     *
     * The heading target walks at yaw_rate_rads, so that rate is fed forward,
     * resolved from NED down into the body frame (the bottom row of the
     * body->NED matrix). Without it the heading loop would lag every commanded
     * turn by rate / CFG_ANGLE_YAW_P.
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
