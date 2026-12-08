#include "devices/imu.h"

#include "drivers/imu/imudrv.h"

#include "target.h"

#include <string.h>

eSTATUS_t Imu_Init (Imu_t* pOutSensor, DataReadySignal_t const* pSignal) {

    if (!pOutSensor) {
        return eSTATUS_NULL_ARG;
    }

    memset (pOutSensor, 0, sizeof (Imu_t));

    pOutSensor->align = Align_Compose (IMU_ALIGN, CFG_BOARD_ALIGN);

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

    eSTATUS_t status = eSTATUS_SUCCESS;
    do {

        status = ImuDrv_Init (&pOutSensor->drv);

    } while(0);
    return status;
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
