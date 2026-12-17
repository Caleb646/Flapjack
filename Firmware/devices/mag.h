#ifndef SENSORS_MAG_H
#define SENSORS_MAG_H

#include "common/align.h"

#include "common/maths.h"
#include "core/core.h"

#include "drivers/mag/magdrv.h"

typedef struct {
    MagDriver_t drv;
    char const* name;      // the part, from its SerialDeviceDesc_t
    // Die-to-body rotation: the part's <PART>_ALIGN composed with CFG_BOARD_ALIGN, fixed at init.
    eSensorAlign_t align;
    MagData_t data;        // uT, body frame, before calibration
    Vec3f fieldFiltered;   // uT, body frame, calibrated (CFG_MAG_HARD_IRON_UT / CFG_MAG_SOFT_IRON)
    uint32_t usLastUpdate;
} Mag_t;

/* How many magnetometers the board header declares. */
uint32_t Mag_Count (void);

/* Starts the board's index-th magnetometer. pSignal may be NULL, in which case
 * Mag_Update polls the part on its own. */
eSTATUS_t Mag_Init (uint32_t index, DataReadySignal_t const* pSignal, Mag_t* pOutSensor);
eSTATUS_t Mag_Update (Mag_t* pOutSensor);

#endif // SENSORS_MAG_H
