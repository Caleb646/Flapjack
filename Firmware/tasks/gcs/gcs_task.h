#ifndef TASKS_GCS_GCS_TASK_H
#define TASKS_GCS_GCS_TASK_H

/*
 * Task bodies for the gcs. The wire protocol, the UART and the
 * buffering all live in tasks/gcs/gcs.c. These are just the loops
 * that drive it. They follow the same shape as every other task here: the
 * _Update blocks internally, so the body needs no delay of its own.
 */

#include "core/core.h"

// Deframes inbound traffic and dispatches to the registered handlers.
void Gcs_RxTask (void* args);

// Forwards the other core's log text and sends the telemetry (telemetry.c).
// It never logs itself; see gcs.c.
void Gcs_TxTask (void* args);

// Runs TinyUSB for the USB link. Boards with GCS_USB only.
void Gcs_UsbTask (void* args);

#endif // TASKS_GCS_GCS_TASK_H
