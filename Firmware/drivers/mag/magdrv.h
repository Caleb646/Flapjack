#ifndef DRIVERS_MAG_MAG_DRIVER_H
#define DRIVERS_MAG_MAG_DRIVER_H

/*
 * Generic, device-agnostic magnetometer driver interface.
 *
 * The application layer (devices/mag.c) talks to the hardware only through the
 * MagDriver_t vtable below, so backends are interchangeable. The driver profile
 * (drivers/profiles/<profile>.cmake) picks one at compile time with
 * select_driver(). A backend implements `Read`/`IsDataReady` and `MagDrv_Init`,
 * which binds a MagDriver_t to its private state.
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
 * Fill in pOutDriver->cfg first. This function reads it and does NOT clear the
 * struct, which is the same contract UartPort_Init and SpiDev_Init follow.
 */
eSTATUS_t MagDrv_Init (MagDriver_t* pOutDriver);

#endif // DRIVERS_MAG_MAG_DRIVER_H
