#include "devices/imu.h"

#include "drivers/imu/imudrv.h"

#include "target.h"

#include <string.h>

typedef struct {
    ImuDrvInit_t Init;
    SerialDeviceDesc_t dev;
    eSensorAlign_t align; // die -> board
} ImuEntry_t;

/*
 * Every IMU the board header declares, one block per part this layer knows.
 * ORDER IS PRIORITY: Imu_Task runs the first entry the board declares.
 */
static ImuEntry_t const s_Imus[] = {
#if defined(BMI323_SPI_BUS_ID)
    {
        .Init  = Bmi323_Init,
        .dev   = {
            .name  = "bmi323",
            .busId = BMI323_SPI_BUS_ID,
            .spi   = { .pNssPort = BMI323_NSS_GPIO_PORT, .nssPin = BMI323_NSS_GPIO_PIN },
#if defined(BMI323_INT_GPIO_PORT)
            .pDrdyPort = BMI323_INT_GPIO_PORT,
            .drdyPin   = BMI323_INT_GPIO_PIN,
#endif
        },
        .align = BMI323_ALIGN,
    },
#endif
};

/* A variable rather than ARRAY_SIZE: on a board with no IMU the list is empty,
 * and a literal 0 in a comparison trips -Wtype-limits. */
static uint32_t const s_ImuCount = ARRAY_SIZE (s_Imus);

uint32_t Imu_Count (void) {

    return s_ImuCount;
}

eSTATUS_t Imu_Init (uint32_t index, DataReadySignal_t const* pSignal, Imu_t* pOutSensor) {

    if (!pOutSensor) {
        return eSTATUS_NULL_ARG;
    }
    if (index >= s_ImuCount) {
        return eSTATUS_INVALID_ARG;
    }

    memset (pOutSensor, 0, sizeof (Imu_t));

    ImuEntry_t const* pEntry = &s_Imus[index];
    pOutSensor->name         = pEntry->dev.name;
    pOutSensor->align        = Align_Compose (pEntry->align, CFG_BOARD_ALIGN);

    /* Headroom for vibration, not for flight rates: props-off idle already
     * swung the accel 1.2 g, and vibration grows with motor speed. */
    pOutSensor->drv.cfg.accRange  = eIMU_ACC_RANGE_8G;
    pOutSensor->drv.cfg.gyroRange = eIMU_GYRO_RANGE_1000;
    /* Four times the 800 Hz loop rate, so Imu_Task can filter the band above
     * 400 Hz before it decimates instead of letting it fold into the loop. */
    pOutSensor->drv.cfg.odr       = eIMU_ODR_3200;
    if (pSignal) {
        pOutSensor->drv.cfg.signal = *pSignal;
    }

    return pEntry->Init (&pEntry->dev, &pOutSensor->drv);
}

eSTATUS_t Imu_Update (Imu_t* pSensor) {

    if(!pSensor) {
        return eSTATUS_NULL_ARG;
    }

    eSTATUS_t status = pSensor->drv.Read (pSensor->drv.ctx, false, &pSensor->data);
    if (STATUS_FAIL (status)) {
        return status;
    }

    /*
     * Backends report specific force as the part measures it (a - g), so a
     * level sensor with its z axis pointing down reads -9.81 there. This
     * project's convention is the opposite sign: level and still reads
     * (0, 0, +9.81) in FRD (see msgs/proto/defs/sim.proto and the Madgwick
     * filter's own comment in common/filter.c). Hence the whole-vector negation.
     *
     * Only the accel is negated. This is a reflection (det = -1), not a
     * rotation, and pushing a reflection through a gyro inverts the sense of
     * every rotation about a mirrored axis. That is also why it cannot be folded
     * into `align`: eSensorAlign_t can only express proper rotations, which
     * makes the mistake impossible to write rather than merely discouraged.
     */
    for (uint32_t i = 0; i < pSensor->data.count; ++i) {
        ImuSample_t* pS = &pSensor->data.samples[i];
        pS->accel.x     = -pS->accel.x;
        pS->accel.y     = -pS->accel.y;
        pS->accel.z     = -pS->accel.z;

        // Rotate from the sensor die frame to body FRD (forward-right-down). Accel and gyro
        // share the same rotation, applied in place.
        Align_Apply (pSensor->align, &pS->accel, &pS->accel);
        Align_Apply (pSensor->align, &pS->gyro, &pS->gyro);
    }

    pSensor->usLastUpdate = GetMicroseconds ();

    return eSTATUS_SUCCESS;
}
