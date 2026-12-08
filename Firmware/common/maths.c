#include "common/maths.h"

#include <math.h>

float clipf32 (float v, float lower, float upper) {
    /*
     * The test is `!(v >= lower)` rather than `v < lower` so that NaN takes this
     * branch.
     *
     * Every comparison against NaN is false. The obvious `v < lower` form
     * therefore returned NaN unchanged, which quietly broke the one guarantee this
     * function exists to make: that its result lies within [lower, upper].
     * Callers cast the result to an integer. For example, Mixer_MixServos does
     * `(uint16_t)clipf32(us, 500, 2500)`. Converting NaN to an integer is
     * undefined behaviour, and on this target it gives 0. A 0 us pulse width is
     * -1.5x full travel, which commands a servo 135 deg past its own mechanical
     * stop. That exact value (-2.356 rad) showed up in the SIL when the flight
     * model diverged and fed NaN back to the FC.
     *
     * NaN clamps to `lower` because that is the cheapest way to restore the
     * range guarantee, NOT because full negative deflection is a good failsafe.
     * A caller that needs NaN to mean "neutral" has to handle that itself. This
     * function only promises that its output is in range.
     */
    if (!(v >= lower)) {
        return lower;
    }
    if (v > upper) {
        return upper;
    }
    return v;
}

void Quat_ToEulerDeg (Vec4f const* pQuat, Vec3f* pOutEuler) {

    float q1 = pQuat->q1;
    float q2 = pQuat->q2;
    float q3 = pQuat->q3;
    float q4 = pQuat->q4;

    /*
     * Page 6 of the Madgwick report gives these formulas for (S)(E)q, which is
     * the Earth frame expressed relative to the sensor frame. Flight code wants
     * the opposite: the body attitude relative to Earth, (E)(S)q, which is the
     * conjugate. Using the report's formulas verbatim negates all three angles.
     *
     * Substituting the conjugate (q1, -q2, -q3, -q4) flips the sign of the
     * second term in each expression, which is what appears below. The roll
     * form reduces to the standard aerospace ZYX extraction,
     * atan2(2(q1*q2 + q3*q4), 1 - 2(q2^2 + q3^2)).
     *
     * NOTE: atan2f returns values between -pi and +pi, so its output jumps from
     * +pi to -pi. Yaw and roll both come from it and both can wrap; roll does
     * so once the vehicle passes inverted. Pitch comes from asinf, which is
     * limited to +/-90 deg and never wraps.
     *
     * NOTE: atan2f and asinf keep no state, so concurrent calls are safe. The
     * one shared thing they can touch is errno, which asinf may set on an
     * argument outside [-1, 1]. configUSE_NEWLIB_REENTRANT is off, so errno is
     * a single global across tasks; nothing here reads it.
     */
    pOutEuler->yaw = RAD2DEG (atan2f (2.0F * q2 * q3 + 2.0F * q1 * q4, 2.0F * q1 * q1 + 2.0F * q2 * q2 - 1));

    pOutEuler->pitch = RAD2DEG (-asinf (2.0F * q2 * q4 - 2.0F * q1 * q3));

    pOutEuler->roll =
    RAD2DEG (atan2f (2.0F * q3 * q4 + 2.0F * q1 * q2, 2.0F * q1 * q1 + 2.0F * q4 * q4 - 1.0F));
}

Vec4f Quat_FromEulerRad (float roll, float pitch, float yaw) {

    float cr = cosf (0.5F * roll);
    float sr = sinf (0.5F * roll);
    float cp = cosf (0.5F * pitch);
    float sp = sinf (0.5F * pitch);
    float cy = cosf (0.5F * yaw);
    float sy = sinf (0.5F * yaw);

    Vec4f q;
    q.q1 = (cr * cp * cy) + (sr * sp * sy);
    q.q2 = (sr * cp * cy) - (cr * sp * sy);
    q.q3 = (cr * sp * cy) + (sr * cp * sy);
    q.q4 = (cr * cp * sy) - (sr * sp * cy);
    return q;
}
