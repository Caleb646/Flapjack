#ifndef MOTION_CONTROL_FILTER_H
#define MOTION_CONTROL_FILTER_H

#include "common/maths.h"
#include "core/core.h"

#include <stdbool.h>
#include <stdint.h>

/*
 * A first-order (PT1) low-pass filter, set by its CUTOFF frequency rather than
 * by a fixed coefficient.
 *
 * The obvious form is y += alpha * (x - y) with a constant alpha, which is what
 * this struct used to hold. That ties the corner frequency to the SAMPLE RATE:
 * f_c = alpha / (2*pi*dt*(1 - alpha)). Every loop here is paced by its sensor
 * rather than by a fixed clock. The rate PID follows the IMU, and in the SIL the
 * same build has been measured running anywhere from 250 to 366 Hz, depending
 * only on host load. A constant alpha would let the corner wander with that
 * rate, which is the same class of bug a hard-coded loop period invites. Taking
 * dt on every call and deriving alpha from it keeps the corner where it was
 * configured.
 *
 * cutoffHz <= 0 disables the filter and Update passes its input straight
 * through, so a configured 0 means "no filtering" rather than "filter
 * everything away".
 */
typedef struct {
    struct {
        float cutoffHz; // -3 dB corner in Hz. A value <= 0 disables the filter (pass-through).
    } cfg;
    float state;
    bool  hasState;
} LowPassFilter_t;

/*
 * Vertical estimator: a third-order complementary filter fusing baro-derived
 * altitude with the vertical acceleration recovered from the IMU.
 *
 * Baro alone is steady in the long run, but it lags and is noisy by about a
 * metre from one sample to the next. Integrated accel is smooth and immediate,
 * but it drifts without bound. So the filter predicts from accel at the IMU
 * rate and corrects towards the baro at the much slower baro rate. That is why
 * predict and correct are separate calls rather than one update: different
 * sensors drive them, arriving on different clocks (800 Hz against ~50 Hz).
 *
 * The third state is the accelerometer's vertical bias. Without it a constant
 * offset of even 0.05 m/s^2, well inside a good part's spec, integrates into
 * a standing velocity error that the altitude correction can only fight, never
 * cancel, leaving a permanent climb-rate bias. Estimating it costs one gain and
 * one float.
 *
 * Sign convention: alt and vz are UP-positive metres and metres/second, because
 * that is what an altitude reads like. Converting to NED's down-positive
 * convention happens where nav.c publishes (it negates), not in this filter.
 */
typedef struct {
    struct {
        float kAlt;    // altitude error -> altitude    [1/s]
        float kVel;    // altitude error -> velocity    [1/s^2]
        float kBias;   // altitude error -> accel bias  [1/s^3]
        float maxBias; // clamp on the bias estimate    [m/s^2]
    } cfg;
    float alt;       // metres above the datum, up positive
    float vz;        // metres/second, up positive
    float accelBias; // m/s^2, estimated vertical accelerometer bias
} AltitudeFilter_t;

/*
 * The baro's slow offset, estimated against GPS altitude, for nav to subtract
 * before AltitudeFilter_Correct. Baro is precise over seconds but drifts over
 * minutes with weather and temperature. GPS altitude does not drift, but it is
 * noisy by metres. A low-pass of their difference with a long time constant
 * keeps the GPS's accuracy without letting its noise through. In the SIL, 3 m
 * of GPS altitude noise becomes ~0.07 m of offset noise at tau = 100 s. The cost is lag:
 * a steady drift is tracked rate * tau behind.
 *
 * GPS reports MSL altitude, and nav reports height above the boot baro datum.
 * So the first step is the GPS altitude of that datum, averaged over the datum
 * window. A single fix carries the receiver's full altitude noise, and the
 * offset would then shift nav's altitude by that much. No offset is estimated
 * until the datum is set.
 *
 * navAlt is the filter's own altitude, which already has this offset taken
 * out. The update therefore integrates the remaining error (navAlt against
 * GPS), which is a first-order low-pass because the altitude filter settles in
 * well under a second, far faster than tau.
 */
typedef struct {
    struct {
        float tauS;    // time constant of the offset estimate   [s]
        float datumS;  // GPS datum averaging window            [s]
    } cfg;
    float datumSum;      // sum of (gpsAlt - navAlt) in the window [m]
    uint32_t datumCount;
    float datumElapsed;  // [s]
    float gpsDatum;      // GPS altitude of nav's alt = 0           [m MSL]
    bool haveDatum;
    float offset;        // baro altitude minus true height         [m]
} BaroOffset_t;

/*
 * Horizontal estimator: the same third-order complementary filter as
 * AltitudeFilter, one axis each for North and East, fusing GPS with the
 * horizontal acceleration recovered from the IMU.
 *
 * It has the same shape, for the same reasons, as the vertical channel. GPS is
 * steady in the long run, but it arrives at only ~10 Hz and carries metres of
 * position noise. Integrated accel is smooth and immediate but drifts without
 * bound. So the filter predicts from accel at the IMU rate and corrects towards
 * GPS at the receiver's rate. These are two calls rather than one because
 * different sensors on different clocks drive them.
 *
 * WHAT THE BIAS STATE IS FOR HERE. It is not what the vertical one is for. On
 * the vertical axis it absorbs a sensor offset. On these two it absorbs any
 * standing horizontal specific force that does not come from real acceleration.
 * That force is dominated by ATTITUDE ERROR, not by the part. A tilt error of
 * theta leaks g*sin(theta) into the rotated horizontal accel, so 1 deg of tilt
 * error is 0.17 m/s^2. GPS is what shows that the vehicle is not really
 * accelerating that way. That is why maxBias is far larger than the vertical filter's: it has to
 * accommodate the tilt errors it exists to absorb, not just a healthy part.
 *
 * WHY THE CORRECTION TAKES BOTH POSITION AND VELOCITY, when the baro gives only
 * one measurement. The receiver reports both, and velocity is much the less
 * noisy of the two. The SIL's own model puts 0.1 m/s of noise on velocity
 * against metres on position (SensorGps.xml). So velocity drives the bias,
 * which is the state that matters, and position only trims position. Differentiating the
 * position instead would hand the bias the noisiest signal available.
 *
 * Sign convention: NED, with north and east positive. Index 0 is North and 1 is
 * East. The down axis belongs to AltitudeFilter, not to this filter.
 */
#define HORIZ_AXES 2

typedef struct {
    struct {
        float kPos;    // position error -> position    [1/s]
        float kVel;    // velocity error -> velocity    [1/s]
        float kBias;   // velocity error -> accel bias  [1/s^2]
        float maxBias; // clamp on the bias estimate    [m/s^2]
    } cfg;
    float pos[HORIZ_AXES];       // metres from the origin, N then E
    float vel[HORIZ_AXES];       // metres/second, N then E
    float accelBias[HORIZ_AXES]; // m/s^2, N then E
} HorizontalFilter_t;

typedef struct {
    // estimated orientation quaternion
    Vec4f qEst;
    // gyro bias error
    Vec3f gbias;
    struct {
        float gyroMeasureErrorDegs;
        float gyroMeasureDriftDegs;
    } cfg;
    // Beta (β), the gain on the gradient correction [rad/s]
    float beta;
    float zeta;
    /*
     * How far the ACCELEROMETER is allowed to drag the estimate on the next
     * update. 1.0 means "as configured". Init sets it to 1.0, so a caller that
     * never touches it gets the unmodified filter.
     *
     * It exists because the caller sometimes knows something about the
     * accelerometer that this filter cannot see. nav.c can subtract the
     * vehicle's own translational acceleration when it has GPS velocity. When
     * it cannot, the reading is a false vertical that the filter would converge
     * on at full rate.
     *
     * It applies to the accelerometer only, in BOTH paths. It must never slow
     * the heading correction. The two paths do this differently, and filter.c
     * explains why at each site. The 9DOF path (with the magnetometer) scales the
     * accel rows of the gradient. The 6DOF path (no magnetometer) has to scale
     * beta instead: with no mag rows to weigh against, normalising the gradient
     * divides a common factor on the accel rows straight back out.
     */
    float accelTrust;
    // reference direction of the magnetic field in the earth frame
    float bx;
    float bz;
    uint32_t usLastUpdateTime;
} MadgwickFilter_t;

// clang-format off

eSTATUS_t MadgwickFilter_Update (MadgwickFilter_t* pFilter, Vec3f const* pAccel, Vec3f const* pGyro, Vec3f const* pMag, float dt, Vec3f* pOutAttitude);
void MadgwickFilter_QuatToEuler (MadgwickFilter_t const* pFilter, Vec3f* pOutEuler);
eSTATUS_t MadgwickFilter_Init (MadgwickFilter_t* pFilter);

eSTATUS_t LowPassFilter_Init (LowPassFilter_t* pFilter);
float LowPassFilter_Update (LowPassFilter_t* pFilter, float input, float dt);

eSTATUS_t AltitudeFilter_Init (AltitudeFilter_t* pFilter);
eSTATUS_t AltitudeFilter_Predict (AltitudeFilter_t* pFilter, float accelUp, float dt);
eSTATUS_t AltitudeFilter_Correct (AltitudeFilter_t* pFilter, float baroAlt, float dt);

eSTATUS_t BaroOffset_Init (BaroOffset_t* pOffset);
eSTATUS_t BaroOffset_Update (BaroOffset_t* pOffset, float gpsAlt, float navAlt, float dt);

eSTATUS_t HorizontalFilter_Init (HorizontalFilter_t* pFilter);
eSTATUS_t HorizontalFilter_Predict (HorizontalFilter_t* pFilter, float const* accelNed, float dt);
eSTATUS_t HorizontalFilter_Correct (HorizontalFilter_t* pFilter, float const* posNed,
                                    float const* velNed, float dt);

// clang-format on

#endif // MOTION_CONTROL_FILTER_H
