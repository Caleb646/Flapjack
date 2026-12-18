#include "tasks/gcs/gcs_task.h"

#include "tasks/gcs/gcs.h"

void Gcs_RxTask (void* args) {

    (void)args;
    for (;;) {
        Gcs_RxUpdate ();   // blocks on the next inbound byte
    }
}

/*
 * Runs at the lowest application priority: it only forwards the other core's
 * log text, which can wait. The UART interrupt sends everything else.
 */
void Gcs_TxTask (void* args) {

    (void)args;
    for (;;) {
        Gcs_TxUpdate ();   // blocks until a log line is written
    }
}
