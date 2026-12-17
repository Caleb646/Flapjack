#ifndef DRIVERS_IMU_IMU_DRIVER_H
#define DRIVERS_IMU_IMU_DRIVER_H

/*
 * Generic, device-agnostic IMU driver interface.
 *
 * The application layer (devices/imu.c) talks to the hardware only through the
 * ImuDriver_t vtable below, so backends are interchangeable. Each backend has
 * its own init (declared at the bottom), which binds an ImuDriver_t to the part
 * a SerialDeviceDesc_t describes. devices/imu.c lists the parts the board
 * header declares and picks the init for each.
 *
 * `Read` returns samples in engineering units (accel in m/s2, gyro in deg/s),
 * in the SENSOR's own frame and sign convention. A backend applies only what
 * the part itself dictates, which is the range-dependent scaling. Mounting
 * rotation and this project's accelerometer sign convention are NOT the
 * backend's job. devices/imu.c owns both, so every backend reports the same
 * thing and the conversion is written once (common/align.h).
 *
 * This header is the boundary: it must not depend on any backend header
 * (bmixxx.h).
 */

#include "common/maths.h"
#include "core/core.h"

#include "drivers/device.h"

#include <stdbool.h>
#include <stdint.h>

// Accelerometer full-scale range (g).
typedef uint8_t eImuAccRange_t;
enum {
    eIMU_ACC_RANGE_2G  = 0x00,
    eIMU_ACC_RANGE_4G  = 0x01,
    eIMU_ACC_RANGE_8G  = 0x02,
    eIMU_ACC_RANGE_16G = 0x03
};

// Gyroscope full-scale range (deg/s).
typedef uint8_t eImuGyroRange_t;
enum {
    eIMU_GYRO_RANGE_125  = 0x00,
    eIMU_GYRO_RANGE_250  = 0x01,
    eIMU_GYRO_RANGE_500  = 0x02,
    eIMU_GYRO_RANGE_1000 = 0x03,
    eIMU_GYRO_RANGE_2000 = 0x04
};

// Output data rate (Hz), shared by accel and gyro.
typedef uint8_t eImuOdr_t;
enum {
    eIMU_ODR_50   = 0x07,
    eIMU_ODR_100  = 0x08,
    eIMU_ODR_200  = 0x09,
    eIMU_ODR_400  = 0x0A,
    eIMU_ODR_800  = 0x0B,
    eIMU_ODR_1600 = 0x0C,
    eIMU_ODR_3200 = 0x0D
};

/* Enough for 10 ms of frames at 3.2 kHz, so a task that fell that far behind
 * catches up in one read. */
#define IMU_DRV_MAX_SAMPLES 32U

typedef struct {
    Vec3f accel; // m/s^2
    Vec3f gyro;  // deg/s
} ImuSample_t;

/* Every sample the part produced since the last Read, oldest first, evenly
 * spaced by the part's own ODR clock. A successful Read returns at least one;
 * no new sample is eSTATUS_BUSY. */
typedef struct {
    uint32_t count;
    ImuSample_t samples[IMU_DRV_MAX_SAMPLES];
} ImuData_t;

typedef struct ImuDriver_s {
    void* ctx;
    eSTATUS_t (*Read) (void* ctx, bool forcePolling, ImuData_t* pOutData);
    bool (*IsDataReady) (void* ctx);
    struct {
        eImuAccRange_t accRange;
        eImuGyroRange_t gyroRange;
        eImuOdr_t odr;
        /* Optional. If Notify is set, the backend routes the part's data-ready
         * output to its INT pin and wires up the EXTI line. Leave it zeroed to
         * poll. It is kept here, rather than consumed at init, so a caller can
         * still see whether the interrupt path was requested. */
        DataReadySignal_t signal;
    } cfg;
} ImuDriver_t;

/*
 * Fill in pOutDriver->cfg first. An init reads it and does NOT clear the
 * struct, which is the same contract UartPort_Init follows.
 */
typedef eSTATUS_t (*ImuDrvInit_t) (SerialDeviceDesc_t const* pDev, ImuDriver_t* pOutDriver);

eSTATUS_t Bmi323_Init (SerialDeviceDesc_t const* pDev, ImuDriver_t* pOutDriver);

#endif // DRIVERS_IMU_IMU_DRIVER_H
