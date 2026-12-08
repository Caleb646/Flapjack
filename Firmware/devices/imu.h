#ifndef SENSORS_IMU_H
#define SENSORS_IMU_H

#include "common/align.h"

#include "common/maths.h"
#include "core/core.h"

#include "drivers/device.h"
#include "drivers/imu/imudrv.h"

typedef struct {
    ImuDriver_t drv;
    // Die-to-body rotation: IMU_ALIGN composed with CFG_BOARD_ALIGN, fixed at init.
    eSensorAlign_t align;
    ImuData_t data; // body FRD, in this project's accel sign convention
    uint32_t usLastUpdate;
} Imu_t;

/* pSignal may be NULL, in which case Imu_Update polls the part on its own. */
eSTATUS_t Imu_Init (Imu_t* pOutSensor, DataReadySignal_t const* pSignal);
eSTATUS_t Imu_Update (Imu_t* pOutSensor);

#endif // SENSORS_IMU_H
