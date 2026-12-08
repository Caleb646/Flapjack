#ifndef DRIVERS_BARO_BARO_DRIVER_H
#define DRIVERS_BARO_BARO_DRIVER_H

/*
 * Generic, device-agnostic barometer driver interface.
 *
 * The application layer (devices/baro.c) talks to the hardware only through the
 * BaroDriver_t vtable below, so a real pressure sensor and a simulation backend
 * are interchangeable. A backend implements `Read`/`IsDataReady` and
 * `BaroDrv_Init`, which binds a BaroDriver_t to its private state.
 *
 * `Read` returns pressure already in pascals and temperature in degrees C.
 * Register access, oversampling and the part's own compensation polynomial are
 * the backend's job.
 *
 * This header is the boundary: it must not depend on any backend header.
 */

#include "core/core.h"

#include "drivers/device.h"

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float pressurePa;
    float temperatureC;
} BaroData_t;

typedef struct BaroDriver_s {
    void* ctx;
    eSTATUS_t (*Read) (void* ctx, bool forcePolling, BaroData_t* pOutData);
    bool (*IsDataReady) (void* ctx);
    struct {
        /* Optional. If Notify is set, the backend enables the part's data-ready
         * output and wires up the EXTI line. Zeroed means poll. Output data
         * rate and oversampling settings can be added here later without
         * changing any call site. */
        DataReadySignal_t signal;
    } cfg;
} BaroDriver_t;

/*
 * Fill in pOutDriver->cfg first. This function reads it and does NOT clear the
 * struct, which is the same contract UartPort_Init and SpiDev_Init follow.
 */
eSTATUS_t BaroDrv_Init (BaroDriver_t* pOutDriver);

#endif // DRIVERS_BARO_BARO_DRIVER_H
