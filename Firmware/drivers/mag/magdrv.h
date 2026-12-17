#ifndef DRIVERS_MAG_MAG_DRIVER_H
#define DRIVERS_MAG_MAG_DRIVER_H

/*
 * Generic, device-agnostic magnetometer driver interface.
 *
 * The application layer (devices/mag.c) talks to the hardware only through the
 * MagDriver_t vtable below, so backends are interchangeable. Each backend has
 * its own init (declared at the bottom), which binds a MagDriver_t to the part
 * a SerialDeviceDesc_t describes. devices/mag.c lists the parts the board
 * header declares and picks the init for each.
 *
 * `Read` returns the magnetic field in microtesla, in the die frame. Register
 * access and scaling are the backend's job.
 *
 * This header is the boundary: it must not depend on any backend header.
 */

#include "common/maths.h"
#include "core/core.h"

#include "drivers/device.h"

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    Vec3f field;
} MagData_t;

typedef struct MagDriver_s {
    void* ctx;
    eSTATUS_t (*Read) (void* ctx, bool forcePolling, MagData_t* pOutData);
    bool (*IsDataReady) (void* ctx);
    struct {
        /* Optional. If Notify is set, the backend enables the part's
         * measurement-done output and wires up the EXTI line. Zeroed means poll. */
        DataReadySignal_t signal;
    } cfg;
} MagDriver_t;

/*
 * Fill in pOutDriver->cfg first. An init reads it and does NOT clear the
 * struct, which is the same contract UartPort_Init follows.
 */
typedef eSTATUS_t (*MagDrvInit_t) (SerialDeviceDesc_t const* pDev, MagDriver_t* pOutDriver);

eSTATUS_t Mmc5983_Init (SerialDeviceDesc_t const* pDev, MagDriver_t* pOutDriver);
eSTATUS_t Ist8310_Init (SerialDeviceDesc_t const* pDev, MagDriver_t* pOutDriver);

#endif // DRIVERS_MAG_MAG_DRIVER_H
