#include "tasks/baro/baro_task.h"

#include "devices/baro.h"

#include "drivers/device.h"

#include "umsg_sensors.h"

#include "FreeRTOS.h"
#include "task.h"

#include <stdbool.h>

/*
 * This is a fallback timeout, not the clock. With the data-ready interrupt live,
 * the notification arrives first. It stays at the old poll period, which is half
 * the barometer's 50 Hz sample period, so a board or an emulator that never
 * toggles the pin degrades to exactly the previous behaviour rather than
 * stalling on portMAX_DELAY with no fault. The part free-runs on its own clock,
 * so a 20 ms poll would drift against it and skip samples. Checking twice per
 * period picks each one up within 10 ms, and the call in between simply
 * reports no new data.
 */
#define BARO_POLL_PERIOD_MS 10U

/*
 * NVIC priority for the baro's data-ready line. Baro_DataReady runs at it and calls
 * vTaskNotifyGiveFromISR, so it must sit at or below the kernel's syscall
 * ceiling. That means numerically >=, because lower numbers preempt. It is
 * asserted here because this is the layer that knows the ceiling:
 * drivers/io/exti.c takes the number on trust to avoid pulling FreeRTOSConfig.h
 * into drivers/.
 */
#define BARO_DRDY_IRQ_PRIORITY 5U

STATIC_ASSERT (BARO_DRDY_IRQ_PRIORITY >= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY,
               "BARO data-ready ISR must not preempt the FreeRTOS kernel");

static Baro_t s_baro;

/* Taken at the data-ready edge. The read waits on a bus mutex another part may
 * hold (V1's SPI5 is shared with the mag), so a time taken after it says when
 * the bus came free, not when the sample did. */
static uint32_t volatile s_usDataReady;

/* Runs in ISR context. It only signals; the SPI read happens in the task. */
static void Baro_DataReady (void* ctx) {

    s_usDataReady = GetMicroseconds ();

    BaseType_t higherPriorityTaskWoken = pdFALSE;
    vTaskNotifyGiveFromISR ((TaskHandle_t)ctx, &higherPriorityTaskWoken);
    portYIELD_FROM_ISR (higherPriorityTaskWoken);
}

void Baro_Task (void* args) {

    (void)args;

    /*
     * The notification target is this task, so Baro_Init has to run here rather
     * than from whoever created it. A task notification exists only as part of
     * the task that receives it.
     */
    DataReadySignal_t signal = {
        .Notify      = Baro_DataReady,
        .ctx         = xTaskGetCurrentTaskHandle (),
        .irqPriority = BARO_DRDY_IRQ_PRIORITY,
    };

    /*
     * The primary (entry 0) only: it is the one Nav uses. Running the others
     * too, each published on its own umsg channel, is future work, for when a
     * board carries a second baro.
     */
    if (Baro_Count () > 1U) {
        LOG_WARN ("Board declares %u baros; only the first is used", (unsigned)Baro_Count ());
    }
    if (STATUS_FAIL (Baro_Init (0U, &signal, &s_baro))) {
        LOG_ERROR ("BARO unavailable; task exiting");
        /* Not vTaskDelete: this build uses heap_1, whose vPortFree asserts, and
         * a failed configASSERT resets the FC into the same failure on every boot. */
        vTaskSuspend (NULL);
        return;
    }

    while (true) {

        bool const woken = ulTaskNotifyTake (pdTRUE, pdMS_TO_TICKS (BARO_POLL_PERIOD_MS)) != 0U;

        if (STATUS_OK (Baro_Update (&s_baro))) {
            umsg_sensors_baro_t msg = {
                .timestamp_us = woken ? s_usDataReady : s_baro.usLastUpdate,
                .pressure     = s_baro.data.pressurePa,
                .temperature  = s_baro.data.temperatureC,
            };
            umsg_sensors_baro_publish (&msg);
        }
    }
}
