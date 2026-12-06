#include "tasks/imu/imu_task.h"

#include "common/filter.h"

#include "devices/imu.h"

#include "drivers/device.h"

#include "umsg_rate.h"
#include "umsg_sensors.h"

#include "FreeRTOS.h"
#include "task.h"

#include <stdbool.h>

/*
 * NVIC priority for the BMI323 data-ready line. Imu_DataReady runs at it and
 * calls vTaskNotifyGiveFromISR, so it must sit at or below the kernel's syscall
 * ceiling - numerically >=, since lower numbers preempt. A higher-priority ISR
 * calling a FreeRTOS API preempts the kernel's own critical sections and
 * corrupts it intermittently, which is why this is asserted rather than trusted.
 *
 * The assert lives here because this is the layer that knows: drivers/io/exti.c
 * takes the number on faith to avoid pulling FreeRTOSConfig.h into drivers/.
 */
#define IMU_DRDY_IRQ_PRIORITY 5U

STATIC_ASSERT (IMU_DRDY_IRQ_PRIORITY >= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY,
               "IMU data-ready ISR must not preempt the FreeRTOS kernel");

/*
 * A watchdog, not the clock: with the interrupt live the notification lands
 * first, and a board or an emulator that never toggles the pin degrades to a
 * ~333 Hz poll instead of stalling on portMAX_DELAY with no fault.
 *
 * 3, not 2: a wait of N ticks can end after N-1, so at the 1 kHz tick 2 ms
 * could expire after 1 ms, inside the 1.25 ms sample period. That only cost a
 * wasted status read, but 3 ms always outlasts a period.
 */
#define IMU_DRDY_TIMEOUT_MS 3U

static Imu_t s_imu;

/* rate.gyro's conditioning, here rather than in devices/imu.c so dt comes from
 * the data-ready stamps instead of the read times. */
static LowPassFilter_t s_gyroLpf[3];

/* Taken at the data-ready edge rather than after the SPI read, so neither the
 * task's wake latency nor the read itself lands in the sample time. */
static uint32_t volatile s_usDataReady;

/* ISR context. Signal only - the SPI read happens back in the task. */
static void Imu_DataReady (void* ctx) {

    s_usDataReady = GetMicroseconds ();

    BaseType_t higherPriorityTaskWoken = pdFALSE;
    vTaskNotifyGiveFromISR ((TaskHandle_t)ctx, &higherPriorityTaskWoken);
    portYIELD_FROM_ISR (higherPriorityTaskWoken);
}

void Imu_Task (void* args) {

    (void)args;

    /*
     * The notification target is this task, so Imu_Init has to run here rather
     * than from whoever created it - a task notification has no existence apart
     * from the task that receives it.
     */
    DataReadySignal_t signal = {
        .Notify      = Imu_DataReady,
        .ctx         = xTaskGetCurrentTaskHandle (),
        .irqPriority = IMU_DRDY_IRQ_PRIORITY,
    };

    if (STATUS_FAIL (Imu_Init (&s_imu, &signal))) {
        LOG_ERROR ("Imu unavailable; task exiting");
        /* Not vTaskDelete: this build uses heap_1, whose vPortFree asserts -
         * and a failed configASSERT resets the FC, into the same failure every boot. */
        vTaskSuspend (NULL);
        return;
    }

    LOG_INFO ("Imu initialized successfully");
    /*
     * Running total, not a per-sample tick: a subscriber that reads slower than
     * this task publishes still recovers the true count from whichever message
     * it happens to see, so the pacing metric does not depend on anyone's queue
     * being deep enough.
     */
    umsg_sensors_imu_status_t status = { 0 };

    for (uint32_t i = 0; i < 3U; ++i) {
        s_gyroLpf[i].cfg.cutoffHz = CFG_GYRO_LPF_HZ;
        LowPassFilter_Init (&s_gyroLpf[i]);
    }
    uint32_t usPrevSample = 0U;

    while (true) {

        bool const woken = ulTaskNotifyTake (pdTRUE, pdMS_TO_TICKS (IMU_DRDY_TIMEOUT_MS)) != 0U;

        if (STATUS_OK (Imu_Update (&s_imu))) {
            /* The timeout path has no edge to point at, so it stamps the read. */
            uint32_t const usSample = woken ? s_usDataReady : s_imu.usLastUpdate;
            /* The first interval is measured from boot; the filter seeds from
             * that sample instead of using it. */
            float const dt = (float)(usSample - usPrevSample) * 1.0e-6F;
            usPrevSample   = usSample;

            /* Rate loop first: Control sits above this task, so it runs the
             * moment this publish lands, before Nav's copy goes out. */
            umsg_rate_gyro_t rate = {
                .timestamp_us = usSample,
                .xyz_dps      = { LowPassFilter_Update (&s_gyroLpf[0], s_imu.data.gyro.x, dt),
                                  LowPassFilter_Update (&s_gyroLpf[1], s_imu.data.gyro.y, dt),
                                  LowPassFilter_Update (&s_gyroLpf[2], s_imu.data.gyro.z, dt) },
            };
            umsg_rate_gyro_publish (&rate);

            /* Unfiltered on purpose: Madgwick wants the wideband signal, and the
             * rate-loop filtering belongs to rate.gyro alone. */
            umsg_sensors_imu_t msg = {
                .timestamp_us = usSample,
                .gyro         = { s_imu.data.gyro.x,  s_imu.data.gyro.y,  s_imu.data.gyro.z },
                .accel        = { s_imu.data.accel.x, s_imu.data.accel.y, s_imu.data.accel.z },
                .temperature  = 0.0f,
            };
            umsg_sensors_imu_publish (&msg);

            status.sample_count++;
            umsg_sensors_imu_status_publish (&status);
        }
    }
}
