#include "devices/mag.h"

#include "drivers/mag/magdrv.h"

#include "target.h"

#include <string.h>

static float const s_HardIron[3]    = CFG_MAG_HARD_IRON_UT;
static float const s_SoftIron[3][3] = CFG_MAG_SOFT_IRON;

eSTATUS_t Mag_Init (Mag_t* pOutSensor, DataReadySignal_t const* pSignal) {

    if (!pOutSensor) {
        return eSTATUS_NULL_ARG;
    }

    memset (pOutSensor, 0, sizeof (Mag_t));

    pOutSensor->align = Align_Compose (MAG_ALIGN, CFG_BOARD_ALIGN);

    if (pSignal) {
        pOutSensor->drv.cfg.signal = *pSignal;
    }

    return MagDrv_Init (&pOutSensor->drv);
}

eSTATUS_t Mag_Update (Mag_t* pSensor) {

    if (!pSensor) {
        return eSTATUS_NULL_ARG;
    }

    eSTATUS_t status = pSensor->drv.Read (pSensor->drv.ctx, false, &pSensor->data);
    if (STATUS_FAIL (status)) {
        return status;
    }

    // Rotate from the sensor die frame to body FRD. There is no sign convention to undo:
    // the field is a plain vector, not specific force, so unlike the accel it needs only
    // the rotation.
    Align_Apply (pSensor->align, &pSensor->data.field, &pSensor->data.field);

    Vec3f const* pRaw = &pSensor->data.field;
    float const d[3]  = { pRaw->x - s_HardIron[0], pRaw->y - s_HardIron[1], pRaw->z - s_HardIron[2] };
    float out[3];
    for (uint32_t i = 0U; i < 3U; i++) {
        out[i] = (s_SoftIron[i][0] * d[0]) + (s_SoftIron[i][1] * d[1]) + (s_SoftIron[i][2] * d[2]);
    }

    // TODO: apply low-pass filtering (common/filter.h). Pass-through for now.
    pSensor->fieldFiltered = (Vec3f){ .x = out[0], .y = out[1], .z = out[2] };
    pSensor->usLastUpdate  = GetMicroseconds ();

    return eSTATUS_SUCCESS;
}
