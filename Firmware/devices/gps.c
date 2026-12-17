#include "core/core.h"

#include "devices/gps.h"

#include "drivers/gps/gpsdrv.h"

#include "target.h"

#include <string.h>

typedef struct {
    GpsDrvInit_t Init;
    SerialDeviceDesc_t dev;
} GpsEntry_t;

/*
 * Every receiver the board header declares, one block per receiver type this
 * layer knows. ORDER IS PRIORITY: Gps_Task runs the first entry the board
 * declares. The u-blox backend keeps its frame in file-scope state, so it can
 * serve one receiver.
 */
static GpsEntry_t const s_Gpss[] = {
#if defined(UBLOX_UART_BUS_ID)
    {
        .Init = Ublox_Init,
        .dev  = {
            .name  = "ublox",
            .busId = UBLOX_UART_BUS_ID,
            .uart  = { .baud = UBLOX_BAUD_RATE },
        },
    },
#endif
};

/* A variable rather than ARRAY_SIZE: on a board with no GPS the list is empty,
 * and a literal 0 in a comparison trips -Wtype-limits. */
static uint32_t const s_GpsCount = ARRAY_SIZE (s_Gpss);

uint32_t Gps_Count (void) {

    return s_GpsCount;
}

eSTATUS_t Gps_Init (uint32_t index, DataReadySignal_t const* pSignal, Gps_t* pOutGps) {

    if (!pOutGps) {
        return eSTATUS_NULL_ARG;
    }
    if (index >= s_GpsCount) {
        return eSTATUS_INVALID_ARG;
    }

    memset(pOutGps, 0, sizeof(Gps_t));

    GpsEntry_t const* pEntry = &s_Gpss[index];
    pOutGps->name            = pEntry->dev.name;

    if (pSignal) {
        pOutGps->driver.cfg.signal = *pSignal;
    }

    eSTATUS_t status = pEntry->Init (&pEntry->dev, &pOutGps->driver);
    if (STATUS_FAIL(status)) {
        LOG_ERROR ("Failed to initialize GPS driver");
        return status;
    }

    return eSTATUS_SUCCESS;
}

eSTATUS_t Gps_Update(Gps_t* pGps) {

    if (!pGps) {
        return eSTATUS_NULL_ARG;
    }

    if(!pGps->driver.IsDataReady(pGps->driver.ctx)) {
        return eSTATUS_BUSY;
    }

    return pGps->driver.Read(pGps->driver.ctx, false, &pGps->data);
}

bool Gps_HasFix(Gps_t const* pGps) {

    if (!pGps || pGps->data.fixType == 0U) {
        return false;
    }

    /* Unsigned subtraction, deliberately: a uint32_t of microseconds wraps every
     * ~71.6 minutes, and (now - then) stays correct across the wrap where an
     * absolute comparison would not. */
    return (GetMicroseconds() - pGps->data.usLastFix) < GPS_FIX_TIMEOUT_US;
}
