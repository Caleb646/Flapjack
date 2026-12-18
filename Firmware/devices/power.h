#ifndef DEVICES_POWER_H
#define DEVICES_POWER_H

/*
 * The battery and the +5V_EXT rail, as the flight code needs them: is a
 * battery connected, and is the external 5 V output overloaded.
 *
 * On V4 the FC also runs from USB alone. Then the ESCs and servos are
 * unpowered, and any motor or servo pin driven high back-feeds them through the
 * power board's series resistors (Design/V4/plan.md, the USB-only interlock).
 * `present` is what Control waits for before it drives them.
 *
 * A board with no battery monitor (V1, nucleo, the SIL) reports
 * monitored = false and present = true: it never had that hazard.
 */

#include "core/core.h"

#include <stdbool.h>
#include <stdint.h>

typedef struct PowerMonitor_s PowerMonitor_t;

typedef struct {
    PowerMonitor_t const* pMonitor; // NULL: the board has no battery monitor
    bool monitored;
    bool present;
    bool ext5vFault; // +5V_EXT (GPS, receiver, telemetry) in current limit or thermal shutdown
    float busVolts;
    float currentAmps;
    uint8_t aboveCount;
    uint8_t belowCount;
    bool monitorUp;
    uint32_t msLastInitTry;
} Power_t;

void Power_Init (Power_t* pOutPower);

/* Call every POWER_PERIOD_MS or so; the debounce counts are in calls. */
void Power_Update (Power_t* pPower);

#endif // DEVICES_POWER_H
