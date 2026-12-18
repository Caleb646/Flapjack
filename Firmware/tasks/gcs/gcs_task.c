#include "tasks/gcs/gcs_task.h"

#include "tasks/gcs/gcs.h"

void Gcs_RxTask (void* args) {

    (void)args;
    for (;;) {
        Gcs_RxUpdate ();   // blocks on the next inbound byte
    }
}

/*
 * Runs at the lowest application priority on purpose. A sustained log flood
 * keeps this task permanently runnable, and any higher priority would starve
 * mag (1) and simtlm (1). At equal priority FreeRTOS shares time between them
 * instead (configUSE_TIME_SLICING defaults to 1), so they keep running and the
 * link degrades by dropping text.
 */
void Gcs_TxTask (void* args) {

    (void)args;
    for (;;) {
        Gcs_TxUpdate ();   // blocks until there is text to write
    }
}
