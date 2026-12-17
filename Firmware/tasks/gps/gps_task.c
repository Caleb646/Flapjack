#include "tasks/gps/gps_task.h"

#include "devices/gps.h"

#include "drivers/device.h"
#include "drivers/gps/gpsdrv.h"

#include "umsg_sensors.h"

#include "FreeRTOS.h"
#include "task.h"

#include <stdbool.h>

/*
 * This is a fallback timeout, not the clock. The UART RX ISR signals every
 * completed frame, so the notification normally arrives first. It stays at the
 * old poll period so a receiver that is silent, or a build that passes no
 * signal, degrades to exactly the previous polling behaviour.
 *
 * It must not become portMAX_DELAY, and the reason is stronger here than on the
 * mag and baro tasks. The fix-loss branch below exists for a receiver that has
 * stopped talking, and a receiver that has stopped talking raises no
 * interrupt. Only this timeout can wake the task to notice. Blocking forever
 * would leave a dead antenna looking like a good fix indefinitely.
 *
 * Waking per frame also narrows the window the old 100 Hz poll left open. The
 * driver holds exactly ONE assembled frame (s_LatestUbxFrame in
 * drivers/gps/gps.c), and a second frame landing before this task consumes the
 * first overwrites it. That window is now this task's scheduling latency
 * instead of a full poll period.
 */
#define GPS_POLL_PERIOD_MS 10U

/*
 * NVIC priority for the GPS UART. Gps_DataReady runs at it and calls
 * vTaskNotifyGiveFromISR, so it must sit at or below the kernel's syscall
 * ceiling. That means numerically >=, because lower numbers preempt. It is
 * asserted here because this is the layer that knows the ceiling: drivers/
 * takes the number on trust to avoid pulling FreeRTOSConfig.h down there.
 */
#define GPS_RX_IRQ_PRIORITY 5U

STATIC_ASSERT (GPS_RX_IRQ_PRIORITY >= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY,
               "GPS RX ISR must not preempt the FreeRTOS kernel");

static Gps_t s_Gps;

/* End of the latest assembled frame. The driver holds one frame and this one
 * stamp, and both are replaced by the next frame together. */
static uint32_t volatile s_usFrameEnd;

/* Runs in ISR context, once per assembled frame. It only signals; the parse
 * happens in the task. */
static void Gps_DataReady (void* ctx) {

    s_usFrameEnd = GetMicroseconds ();

    BaseType_t higherPriorityTaskWoken = pdFALSE;
    vTaskNotifyGiveFromISR ((TaskHandle_t)ctx, &higherPriorityTaskWoken);
    portYIELD_FROM_ISR (higherPriorityTaskWoken);
}

void Gps_Task (void* args) {

    (void)args;

    /*
     * The notification target is this task, so Gps_Init has to run here rather
     * than from whoever created it. A task notification exists only as part of
     * the task that receives it.
     */
    DataReadySignal_t signal = {
        .Notify      = Gps_DataReady,
        .ctx         = xTaskGetCurrentTaskHandle (),
        .irqPriority = GPS_RX_IRQ_PRIORITY,
    };

    // Entry 0 only: the u-blox backend can serve one receiver.
    if (Gps_Count () > 1U) {
        LOG_WARN ("Board declares %u GPS receivers; only the first is used", (unsigned)Gps_Count ());
    }
    if (STATUS_FAIL (Gps_Init (0U, &signal, &s_Gps))) {
        LOG_ERROR ("GPS unavailable; task exiting");
        /* Not vTaskDelete: this build uses heap_1, whose vPortFree asserts, and
         * a failed configASSERT resets the FC into the same failure on every boot. */
        vTaskSuspend (NULL);
        return;
    }

    /* Latches the last published validity, so the loss of a fix is announced
     * exactly once rather than at the 100 Hz poll rate. Starts false so a board
     * that never gets a fix stays silent instead of reporting a loss at boot. */
    bool hadFix = false;

    while (true) {

        (void)ulTaskNotifyTake (pdTRUE, pdMS_TO_TICKS (GPS_POLL_PERIOD_MS));

        /*
         * Publish only on SUCCESS, which the driver returns only for a message
         * that actually carried a position. Everything else is ordinary traffic,
         * NOT an error, and must not be logged. The 10 ms fallback timeout wakes
         * this task far more often than a 10 Hz receiver emits frames, so most
         * iterations still return eSTATUS_BUSY (nothing assembled yet). Other
         * message types and a receiver reporting no lock account for most of
         * the rest. Logging any of those would put ~100 lines/second onto the
         * shared debug UART, and a log flood starves the low-priority tasks.
         *
         * Rc_Task follows the same rule for the same reason.
         */
        if (STATUS_OK (Gps_Update (&s_Gps))) {
            umsg_sensors_gps_t msg = {
                .timestamp_us = s_usFrameEnd,
                .lat          = s_Gps.data.latitude,
                .lon          = s_Gps.data.longitude,
                .alt          = s_Gps.data.altitude,
                .vel_ned      = { s_Gps.data.velNed[0], s_Gps.data.velNed[1], s_Gps.data.velNed[2] },
                .h_acc        = s_Gps.data.hAcc,
                .v_acc        = s_Gps.data.vAcc,
                .fix_type     = s_Gps.data.fixType,
                .sats         = s_Gps.data.satellitesInUse,
            };
            umsg_sensors_gps_publish (&msg);
            hadFix = true;
        } else if (hadFix && !Gps_HasFix (&s_Gps)) {
            /*
             * The fix is no longer real: either the receiver reported loss of
             * lock, or it went silent and timed out. Say so on the topic rather
             * than simply going quiet. Subscribers hold the last value they were
             * given, so silence leaves a stale fix looking current forever. This
             * is also why Rc_Update publishes on its own clock.
             *
             * Position and velocity are left at their last known values, because
             * a return-to-home wants that point. Only fix_type and sats are
             * cleared, and fix_type 0 is what marks the rest as not current.
             * h_acc and v_acc still carry the last fix's accuracies.
             */
            umsg_sensors_gps_t msg = {
                .timestamp_us = GetMicroseconds (),
                .lat          = s_Gps.data.latitude,
                .lon          = s_Gps.data.longitude,
                .alt          = s_Gps.data.altitude,
                .vel_ned      = { s_Gps.data.velNed[0], s_Gps.data.velNed[1], s_Gps.data.velNed[2] },
                .h_acc        = s_Gps.data.hAcc,
                .v_acc        = s_Gps.data.vAcc,
                .fix_type     = 0U,
                .sats         = 0U,
            };
            umsg_sensors_gps_publish (&msg);
            hadFix = false;
            LOG_WARN ("GPS fix lost");
        }
    }
}
