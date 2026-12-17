#include "tasks/mag/mag_task.h"

#include "devices/mag.h"

#include "drivers/device.h"

#include "target.h"

#include "umsg_sensors.h"

#include "FreeRTOS.h"
#include "task.h"

#include <stdbool.h>

/*
 * This is a fallback timeout, not the clock. With MEAS_M_DONE wired to the INT
 * pin, the notification arrives first. It stays at the old poll period so a
 * board or an emulator that never toggles the pin degrades to exactly the
 * previous behaviour rather than stalling on portMAX_DELAY with no fault.
 *
 * It matches the part's own rate on purpose. Heading is the only consumer and
 * it moves slowly, so mmc5983.c runs the die at 100 Hz and every data-ready is
 * a sample this task actually wants. There is no beat between the poll and the
 * sample rate, and no time spent on the SPI5 bus (shared with the barometer)
 * for samples nobody asks for.
 */
#define MAG_POLL_PERIOD_MS 10U

/*
 * NVIC priority for the mag's data-ready line. Mag_DataReady runs at it and
 * calls vTaskNotifyGiveFromISR, so it must sit at or below the kernel's syscall
 * ceiling. That means numerically >=, because lower numbers preempt. It is
 * asserted here because this is the layer that knows the ceiling:
 * drivers/io/exti.c takes the number on trust to avoid pulling FreeRTOSConfig.h
 * into drivers/.
 */
#define MAG_DRDY_IRQ_PRIORITY 5U

STATIC_ASSERT (MAG_DRDY_IRQ_PRIORITY >= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY,
               "MAG data-ready ISR must not preempt the FreeRTOS kernel");

static Mag_t s_mag;

/* Taken at the data-ready edge. The read waits on a bus mutex another part may
 * hold (V1's SPI5 is shared with the baro, V4's I2C2 with the INA226), so a time
 * taken after it says when the bus came free, not when the sample did. */
static uint32_t volatile s_usDataReady;

/* Runs in ISR context. It only signals; the SPI read happens in the task. */
static void Mag_DataReady (void* ctx) {

    s_usDataReady = GetMicroseconds ();

    BaseType_t higherPriorityTaskWoken = pdFALSE;
    vTaskNotifyGiveFromISR ((TaskHandle_t)ctx, &higherPriorityTaskWoken);
    portYIELD_FROM_ISR (higherPriorityTaskWoken);
}

#if CFG_MAG_RAW_LOG_HZ > 0U
/* The uncalibrated field, which is what `board.py magcal` fits. */
static void Mag_LogRaw (uint32_t usSample) {

    static uint32_t s_usLastLog;
    if ((usSample - s_usLastLog) < (1000000U / CFG_MAG_RAW_LOG_HZ)) {
        return;
    }
    s_usLastLog = usSample;
    LOG_DATA (LOG_DATA_TYPE_MAG_RAW, "{" _LOG_JSON_MILLI (x) "," _LOG_JSON_MILLI (y) "," _LOG_JSON_MILLI (z) "}",
              _LOG_MILLI (s_mag.data.field.x), _LOG_MILLI (s_mag.data.field.y), _LOG_MILLI (s_mag.data.field.z));
}
#endif

void Mag_Task (void* args) {

    (void)args;

    /*
     * The notification target is this task, so Mag_Init has to run here rather
     * than from whoever created it. A task notification exists only as part of
     * the task that receives it.
     */
    DataReadySignal_t signal = {
        .Notify      = Mag_DataReady,
        .ctx         = xTaskGetCurrentTaskHandle (),
        .irqPriority = MAG_DRDY_IRQ_PRIORITY,
    };

    /*
     * The primary (entry 0) only: it is the one Nav uses. Running the others
     * too, each published on its own umsg channel, is future work, for when
     * a second mag (V4's GPS compass) has a driver and something to use it.
     */
    if (Mag_Count () > 1U) {
        LOG_WARN ("Board declares %u mags; only the first is used", (unsigned)Mag_Count ());
    }
    if (STATUS_FAIL (Mag_Init (0U, &signal, &s_mag))) {
        LOG_ERROR ("MAG unavailable; task exiting");
        /* Not vTaskDelete: this build uses heap_1, whose vPortFree asserts, and
         * a failed configASSERT resets the FC into the same failure on every boot. */
        vTaskSuspend (NULL);
        return;
    }

    while (true) {

        bool const woken = ulTaskNotifyTake (pdTRUE, pdMS_TO_TICKS (MAG_POLL_PERIOD_MS)) != 0U;

        if (STATUS_OK (Mag_Update (&s_mag))) {
            umsg_sensors_mag_t msg = {
                .timestamp_us = woken ? s_usDataReady : s_mag.usLastUpdate,
                .field        = { s_mag.fieldFiltered.x, s_mag.fieldFiltered.y, s_mag.fieldFiltered.z },
            };
            umsg_sensors_mag_publish (&msg);
#if CFG_MAG_RAW_LOG_HZ > 0U
            Mag_LogRaw (msg.timestamp_us);
#endif
        }
    }
}
