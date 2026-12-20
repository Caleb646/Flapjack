#ifndef TASKS_GCS_TELEMETRY_H
#define TASKS_GCS_TELEMETRY_H

#include "core/core.h"

/* The telemetry messages in flapjack.proto (Attitude ... MagRaw), sent on every
 * gcs link, each when its source has news or its keepalive is due. A stream
 * command changes one message's rate. Every build, from gcstx (gcs_task.c). */

// Subscribes to the sources. Call once, from the task that calls Telemetry_Update.
void Telemetry_Init (void);

// Runs a pass if one is due (every 10 ms) and returns the ticks until the next.
uint32_t Telemetry_Update (void);

#endif // TASKS_GCS_TELEMETRY_H
