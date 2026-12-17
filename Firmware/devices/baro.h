#ifndef SENSORS_BARO_H
#define SENSORS_BARO_H

#include "core/core.h"

#include "drivers/baro/barodrv.h"

typedef struct {
    BaroDriver_t drv;
    char const* name; // the part, from its SerialDeviceDesc_t
    BaroData_t data;
    uint32_t usLastUpdate;
} Baro_t;

float Baro_PressureToAltitude (float pressurePa, float referencePa, float referenceTempC);

/* How many barometers the board header declares. */
uint32_t Baro_Count (void);

/* Starts the board's index-th barometer. pSignal may be NULL, in which case
 * Baro_Update polls the part on its own. */
eSTATUS_t Baro_Init (uint32_t index, DataReadySignal_t const* pSignal, Baro_t* pOutSensor);
eSTATUS_t Baro_Update (Baro_t* pSensor);

#endif // SENSORS_BARO_H
