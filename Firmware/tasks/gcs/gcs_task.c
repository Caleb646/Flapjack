#include "tasks/gcs/gcs_task.h"

#include "tasks/gcs/gcs.h"
#include "tasks/gcs/telemetry.h"

void Gcs_RxTask (void* args) {

    (void)args;
    for (;;) {
        Gcs_RxUpdate ();   // blocks on the next inbound byte
    }
}

/*
 * Runs at the lowest application priority: it only forwards the other core's
 * log text and encodes the telemetry, both of which can wait. The UART
 * interrupt sends everything.
 */
void Gcs_TxTask (void* args) {

    (void)args;
    Telemetry_Init ();
    for (;;) {
        // Telemetry if it is due, then block until a log line or its next pass.
        Gcs_TxUpdate (Telemetry_Update ());
    }
}
