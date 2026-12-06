#include "common/maths.h"

#include <math.h>

float clipf32 (float v, float lower, float upper) {
    /*
     * `!(v >= lower)` rather than `v < lower`, so that NaN takes this branch.
     *
     * Every comparison against NaN is false, so the natural form returned NaN
     * unchanged and quietly broke the one guarantee this function exists to
     * make: that its result lies within [lower, upper]. Callers cast that result
     * to an integer - Mixer_MixServos does `(uint16_t)clipf32(us, 500, 2500)` -
     * and a float-to-integer conversion of NaN is undefined behaviour, which on
     * this target lands on 0. A 0 us pulse width is -1.5x full travel, i.e. a
     * servo commanded 135 deg past its own mechanical stop; that exact value
     * (-2.356 rad) is what showed up in the SIL when the flight model diverged
     * and fed NaN back to the FC.
     *
     * NaN clamps to `lower` because that is the cheapest way to restore the
     * range guarantee, NOT because full negative deflection is a good failsafe.
     * A caller that needs NaN to mean "neutral" has to say so itself - this
     * function's only promise is that what comes out is in range.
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

    // Compute quaternion angles.
    // Then convert angles in radians to degrees.
    /*
     * Page 6 of the Madgwick report gives these for (S)(E)q - the Earth frame
     * expressed relative to the sensor frame. Flight code wants the opposite:
     * the body attitude relative to Earth, (E)(S)q, which is the conjugate.
     * Using the report's formulas verbatim negates all three angles.
     *
     * Substituting the conjugate (q1, -q2, -q3, -q4) flips the sign of the
     * second term in each expression, which is what appears below. The roll
     * form reduces to the standard aerospace ZYX extraction,
     * atan2(2(q1*q2 + q3*q4), 1 - 2(q2^2 + q3^2)).
     *
     * NOTE: atan2f returns values between -pi and +pi. It wraps at 0 --> +pi to -pi --> 0 .
     * Pitch and roll should never wrap but yaw can wrap.
     *
     * NOTE: atan and asin are NON reentrant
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
