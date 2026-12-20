#ifndef MC_PID_H
#define MC_PID_H

#include "target.h"

#include "common/filter.h"
#include "core/core.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#define AXIS_IDX_COUNT    4
#define AXIS_IDX_ROLL     0
#define AXIS_IDX_PITCH    1
#define AXIS_IDX_YAW      2
#define AXIS_IDX_THROTTLE 3

typedef struct {
    float p, i, d;
    /* The largest magnitude the I-term may contribute to the OUTPUT. It is in the
     * same normalised units the controller returns, so 0.3 lets the integrator
     * claim at most 30% of actuator travel. It used to bound the raw accumulated
     * error instead, which made the ceiling depend on the I gain. */
    float integralLimit;
    /* The FILTERED measurement from the last iteration, not the raw one. Both
     * sides of the derivative's difference have to come from the same signal. */
    float prevMeasurement;
    float prevIntegral;
    bool  hasPrevMeasurement;
    /* Set by the caller when something downstream of this axis (the mixer) could
     * not deliver more of its output in that direction. The PID's own +/-1 clip
     * is checked separately; these cover limits it cannot see. */
    bool  limitHigh;
    bool  limitLow;
    /* This filter is on the D path only. P and I deliberately close on the raw
     * measurement. The filter buys noise rejection at the cost of phase lag. The
     * D term is the only one whose noise gain rises with frequency, so it is the
     * only one worth paying that cost for. Filtering the shared input instead
     * would spend the same phase lag on P, which is the dominant term. */
    LowPassFilter_t dLpf;
    /* The last update's terms, before the output clip, for telemetry (RateLoop).
     * dTerm is the signed contribution: the output is pTerm + iTerm + dTerm. */
    float pTerm, iTerm, dTerm;
} PidAxis_t;

typedef struct {

    PidAxis_t axes[AXIS_IDX_COUNT];
    uint32_t usLastUpdateTime;

} Pid_t;

eSTATUS_t Pid_Init (Pid_t* pOutPid);

/*
 * Clears every piece of history one axis carries: the integrator, the derivative's
 * previous sample, and the D filter's state. Callers reset on arming and on
 * mode entry. Resetting through this function, rather than setting the fields
 * directly, means a newly added piece of state cannot be silently left stale at
 * those call sites.
 */
void Pid_ResetAxis (PidAxis_t* pAxis);

float Pid_UpdateAxis (PidAxis_t* pAxis, float current, float target, float dt);


#endif // MC_PID_H