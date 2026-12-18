#ifndef DRIVERS_POWER_INA226_H
#define DRIVERS_POWER_INA226_H

/*
 * INA226 battery monitor on the power board (Design/V4/plan.md, Firmware
 * changes). It runs from the FC's +3V3, so it answers on USB power alone, and
 * an answer proves only that the FC is up, not the battery: read the bus
 * voltage for that.
 */

#include "core/core.h"

#include "drivers/device.h"

typedef struct {
    float busVolts;
    float currentAmps; // positive discharging the battery; bench-unverified sign, untrimmed
} Ina226Data_t;

/* One INA226 per board: the driver keeps its device in file-scope state. */
eSTATUS_t Ina226_Init (SerialDeviceDesc_t const* pDev);

/* eSTATUS_BUSY until a conversion completes after the previous read. */
eSTATUS_t Ina226_Read (Ina226Data_t* pOutData);

#endif // DRIVERS_POWER_INA226_H
