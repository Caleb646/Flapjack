#include "tasks/power/power_task.h"

#include "devices/power.h"

#include "umsg_power.h"

#include "FreeRTOS.h"
#include "task.h"

#include <stdbool.h>

/* The INA226 converts every 8.8 ms, so each poll has a fresh reading. The
 * debounce in devices/power.c counts polls: 150 ms to appear, 0.5 s to go. */
#define POWER_PERIOD_MS 50U

static Power_t s_Power;

void Power_Task (void* args) {

    (void)args;

    Power_Init (&s_Power);

    /* Published every period, not on change, so a consumer that subscribes
     * late still learns the state. */
    bool wasPresent = false;
    bool wasFault   = false;
    TickType_t wake = xTaskGetTickCount ();
    while (true) {
        Power_Update (&s_Power);

        umsg_power_battery_t msg = {
            .timestamp_us = GetMicroseconds (),
            .bus_v        = s_Power.busVolts,
            .current_a    = s_Power.currentAmps,
            .monitored    = s_Power.monitored ? 1U : 0U,
            .present      = s_Power.present ? 1U : 0U,
            .ext5v_fault  = s_Power.ext5vFault ? 1U : 0U,
        };
        umsg_power_battery_publish (&msg);

        if (s_Power.monitored && (s_Power.present != wasPresent)) {
            if (s_Power.present) {
                LOG_INFO ("Battery connected: %u mV", (unsigned int)(s_Power.busVolts * 1000.0F));
            } else {
                LOG_WARN ("Battery gone: %u mV", (unsigned int)(s_Power.busVolts * 1000.0F));
            }
        }
        if (s_Power.ext5vFault != wasFault) {
            if (s_Power.ext5vFault) {
                LOG_WARN ("+5V_EXT overloaded (GPS, receiver, telemetry)");
            } else {
                LOG_INFO ("+5V_EXT recovered");
            }
        }
        wasPresent = s_Power.present;
        wasFault   = s_Power.ext5vFault;

        vTaskDelayUntil (&wake, pdMS_TO_TICKS (POWER_PERIOD_MS));
    }
}
