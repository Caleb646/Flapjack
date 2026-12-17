#include "devices/mag.h"

#include "drivers/mag/magdrv.h"

#include "target.h"

#include <string.h>

static float const s_HardIron[3]    = CFG_MAG_HARD_IRON_UT;
static float const s_SoftIron[3][3] = CFG_MAG_SOFT_IRON;

typedef struct {
    MagDrvInit_t Init;
    SerialDeviceDesc_t dev;
    eSensorAlign_t align; // die -> board
} MagEntry_t;

/*
 * Every magnetometer the board header declares, one block per part this layer
 * knows. ORDER IS PRIORITY: the first entry the board declares is the primary,
 * the only one Mag_Task runs.
 */
static MagEntry_t const s_Mags[] = {
#if defined(IST8310_I2C_BUS_ID)
    {
        .Init  = Ist8310_Init,
        .dev   = {
            .name  = "ist8310",
            .busId = IST8310_I2C_BUS_ID,
            .i2c   = { .address = IST8310_I2C_ADDRESS },
#if defined(IST8310_INT_GPIO_PORT)
            .pDrdyPort = IST8310_INT_GPIO_PORT,
            .drdyPin   = IST8310_INT_GPIO_PIN,
#endif
        },
        .align = IST8310_ALIGN,
    },
#endif
#if defined(MMC5983_SPI_BUS_ID)
    {
        .Init  = Mmc5983_Init,
        .dev   = {
            .name  = "mmc5983",
            .busId = MMC5983_SPI_BUS_ID,
            .spi   = { .pNssPort = MMC5983_NSS_GPIO_PORT, .nssPin = MMC5983_NSS_GPIO_PIN },
#if defined(MMC5983_INT_GPIO_PORT)
            .pDrdyPort = MMC5983_INT_GPIO_PORT,
            .drdyPin   = MMC5983_INT_GPIO_PIN,
#endif
        },
        .align = MMC5983_ALIGN,
    },
#endif
};

/* A variable rather than ARRAY_SIZE: on a board with no mag the list is empty,
 * and a literal 0 in a comparison trips -Wtype-limits. */
static uint32_t const s_MagCount = ARRAY_SIZE (s_Mags);

uint32_t Mag_Count (void) {

    return s_MagCount;
}

eSTATUS_t Mag_Init (uint32_t index, DataReadySignal_t const* pSignal, Mag_t* pOutSensor) {

    if (!pOutSensor) {
        return eSTATUS_NULL_ARG;
    }
    if (index >= s_MagCount) {
        return eSTATUS_INVALID_ARG;
    }

    memset (pOutSensor, 0, sizeof (Mag_t));

    MagEntry_t const* pEntry = &s_Mags[index];
    pOutSensor->name         = pEntry->dev.name;
    pOutSensor->align        = Align_Compose (pEntry->align, CFG_BOARD_ALIGN);

    if (pSignal) {
        pOutSensor->drv.cfg.signal = *pSignal;
    }

    return pEntry->Init (&pEntry->dev, &pOutSensor->drv);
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
