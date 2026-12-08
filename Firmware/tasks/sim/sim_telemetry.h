#ifndef TASKS_SIM_SIM_TELEMETRY_H
#define TASKS_SIM_SIM_TELEMETRY_H

#include "core/core.h"

eSTATUS_t SimTelemetry_Init (void);

/* Downlinks a Telemetry frame over the sim link at 50 Hz: nav attitude and the
 * attitude setpoint (as Euler degrees), armed, RC link state, the IMU pacing
 * count, nav position, velocity and validity, the accel residual, the NED
 * origin, mixer saturation since the last frame, and the baro and GPS loopback
 * values with their counts. Registered on CM7 only in the HIL build. */
void SimTelemetry_Task (void* args);

#endif // TASKS_SIM_SIM_TELEMETRY_H
