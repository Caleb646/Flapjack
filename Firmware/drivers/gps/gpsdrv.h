#ifndef DRIVERS_GPS_GPS_DRIVER_H
#define DRIVERS_GPS_GPS_DRIVER_H

/*
 * Generic, device-agnostic GPS driver interface.
 *
 * The application layer (devices/gps.c) talks to the receiver only through the
 * GpsDriver_t vtable below. `Read` returns a decoded fix in engineering units.
 * Frame assembly, checksum validation and the UBX parse are the backend's job.
 *
 * `Read` returns SUCCESS only for a message that actually carried a fix. A
 * receiver with no lock (a NAV-PVT without gnssFixOK) and every other message
 * type return eSTATUS_UNSUPPORTED, so a caller that publishes on SUCCESS cannot
 * mistake "no fix" for a fix at 0,0.
 *
 * This header is the boundary: it must not depend on any backend header.
 */

#include "core/core.h"

#include "drivers/device.h"
#include "drivers/serial/uart.h"

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    /* Degrees, as double rather than float. At 37 deg latitude a binary32 degree
     * quantises to ~0.4 m, and umsg_sensors_gps_t carries doubles anyway, so
     * there is no reason to narrow and then widen again. */
    double latitude;
    double longitude;
    float altitude;  // metres above mean sea level
    float velNed[3]; // metres/second, north, east, down
    /* The receiver's own 1-sigma accuracy estimates, metres. */
    float hAcc;
    float vAcc;
    /* GetMicroseconds() at the last message that carried a fix. Compare
     * it only by unsigned subtraction from a later reading. At microsecond
     * resolution a uint32_t wraps every ~71.6 minutes, and (now - then) stays
     * correct across that wrap while an absolute comparison does not. nav.c
     * and control.c use the same idiom. */
    uint32_t usLastFix;
    uint8_t fixType; // 0 = no fix, 1 = dead reckoning, 2 = 2D fix, 3 = 3D fix
    uint8_t satellitesInUse;
} GpsData_t;


typedef struct GpsDriver_s {
    void* ctx;
    eSTATUS_t (*Read) (void* ctx, bool forcePolling, GpsData_t* pOutData);
    bool (*IsDataReady) (void* ctx);
    struct {
        /* Optional. Left zeroed, the driver polls. Unlike the IMU, mag and baro there is no
         * pin and nothing to enable on a part: the receiver's UART interrupt is
         * already running, so a Notify here is raised from the RX ISR once an
         * assembled frame completes. */
        DataReadySignal_t signal;
    } cfg;
} GpsDriver_t;

/*
 * Fill pOutDriver->cfg first. An init reads it and does NOT clear the struct,
 * the same contract that UartPort_Init keeps.
 */
typedef eSTATUS_t (*GpsDrvInit_t) (SerialDeviceDesc_t const* pDev, GpsDriver_t* pOutDriver);

eSTATUS_t Ublox_Init (SerialDeviceDesc_t const* pDev, GpsDriver_t* pOutDriver);


#endif // DRIVERS_GPS_GPS_DRIVER_H