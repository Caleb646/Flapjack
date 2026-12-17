#ifndef SENSORS_IMU_H
#define SENSORS_IMU_H

#include "common/align.h"

#include "common/maths.h"
#include "core/core.h"

#include "drivers/device.h"
#include "drivers/imu/imudrv.h"

typedef struct {
    ImuDriver_t drv;
    char const* name; // the part, from its SerialDeviceDesc_t
    // Die-to-body rotation: the part's <PART>_ALIGN composed with CFG_BOARD_ALIGN, fixed at init.
    eSensorAlign_t align;
    ImuData_t data; // body FRD, in this project's accel sign convention
    uint32_t usLastUpdate;
} Imu_t;

/* How many IMUs the board header declares. */
uint32_t Imu_Count (void);

/* Starts the board's index-th IMU. pSignal may be NULL, in which case
 * Imu_Update polls the part on its own. */
eSTATUS_t Imu_Init (uint32_t index, DataReadySignal_t const* pSignal, Imu_t* pOutSensor);
eSTATUS_t Imu_Update (Imu_t* pOutSensor);

#endif // SENSORS_IMU_H
