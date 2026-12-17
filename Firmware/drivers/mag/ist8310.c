/*
 * IST8310 magnetometer backend, on I2C. On V4 it shares I2C2 with the INA226
 * (target/flapjack_v4/flapjack_v4.h). Facts are from the Isentek datasheet
 * v1.2.
 *
 * The part has no continuous mode: CNTL1 drops back to stand-by after every
 * measurement. So Read takes the finished sample and writes the trigger for the
 * next one, and the rate is the conversion time (6 ms with 16x averaging, so
 * ~150 Hz with the task's latency) rather than a setting. DRDY rises when a
 * measurement completes and falls when the data registers are read.
 */

#include "hal.h"
#include "target.h"

#include "core/core.h"

#include "drivers/bus/i2c.h"

#include "drivers/io/exti.h"

#include "drivers/mag/magdrv.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#define IST8310_WAI_VALUE        0x10U

#define IST8310_REG_WAI          0x00U
#define IST8310_REG_STAT1        0x02U
#define IST8310_REG_DATA_X_L     0x03U
#define IST8310_REG_CNTL1        0x0AU
#define IST8310_REG_CNTL2        0x0BU
#define IST8310_REG_AVGCNTL      0x41U
#define IST8310_REG_PDCNTL       0x42U

#define IST8310_STAT1_DRDY       (1U << 0U)
#define IST8310_CNTL1_SINGLE     0x01U
#define IST8310_CNTL2_SRST       (1U << 0U)
#define IST8310_AVG_16X_ALL      0x24U // 16x on Y (bits 5:3) and on X and Z (bits 2:0)
#define IST8310_PD_NORMAL        0xC0U // the datasheet's "please use this setting"

#define DATA_LEN                 6U   // X, Y, Z, each low byte first
#define MAG_UT_PER_COUNT         0.3F // datasheet resolution, 0.3 uT/LSB

/* Power-on is 50 ms max. The datasheet gives no figure for the soft reset,
 * which "performs the POR routine", so it gets the same wait. */
#define RESET_SETTLE_US          50000U

/* Reads that find no sample before the measurement is assumed lost and
 * re-triggered. Mag_Task reads at least every 10 ms against a 6 ms conversion,
 * so three misses means nothing is coming. */
#define MISSED_READS_BEFORE_KICK 3U

typedef struct Ist8310_s {
    I2cDev_t i2cDev;
    uint32_t missedReads;
} Ist8310_t;

STATIC eSTATUS_t MagWrite (Ist8310_t* pMag, uint8_t reg, uint8_t value) {

    return I2cDev_WriteRegister (&pMag->i2cDev, reg, &value, 1U);
}

STATIC eSTATUS_t MagTrigger (Ist8310_t* pMag) {

    return MagWrite (pMag, IST8310_REG_CNTL1, IST8310_CNTL1_SINGLE);
}

STATIC bool Ist8310_IsDataReady (void* ctx) {

    Ist8310_t* pMag = (Ist8310_t*)ctx;
    if (!pMag) {
        return false;
    }

    uint8_t stat1 = 0U;
    if (I2cDev_ReadRegister (&pMag->i2cDev, IST8310_REG_STAT1, &stat1, 1U) != eSTATUS_SUCCESS) {
        LOG_ERROR ("Failed to read MAG status register");
        return false;
    }
    return (stat1 & IST8310_STAT1_DRDY) > 0U;
}

STATIC eSTATUS_t Ist8310_HwInit (SerialDeviceDesc_t const* pDev, DataReadySignal_t const* pSignal, Ist8310_t* pMag) {

    bool const useInterrupt = Exti_WantsDataReady (pDev, pSignal);

    if (I2cDev_Init (pDev, &pMag->i2cDev) != eSTATUS_SUCCESS) {
        LOG_ERROR ("Failed to initialize I2C device for MAG");
        return eSTATUS_FAILURE;
    }

    /* The reset also returns CNTL2 to DREN = 1, DRP = 1: the DRDY pin driven
     * and active high, which is what the EXTI below expects. */
    DelayMicroseconds (RESET_SETTLE_US);
    GOTO_IF (MagWrite (pMag, IST8310_REG_CNTL2, IST8310_CNTL2_SRST) != eSTATUS_SUCCESS, error, "Failed to soft reset MAG");
    DelayMicroseconds (RESET_SETTLE_US);

    uint8_t wai = 0U;
    GOTO_IF (I2cDev_ReadRegister (&pMag->i2cDev, IST8310_REG_WAI, &wai, 1U) != eSTATUS_SUCCESS, error, "Failed to read MAG chip ID");
    GOTO_IF (wai != IST8310_WAI_VALUE, error, "Invalid MAG chip ID");

    GOTO_IF (MagWrite (pMag, IST8310_REG_AVGCNTL, IST8310_AVG_16X_ALL) != eSTATUS_SUCCESS, error, "Failed to configure MAG averaging");
    GOTO_IF (MagWrite (pMag, IST8310_REG_PDCNTL, IST8310_PD_NORMAL) != eSTATUS_SUCCESS, error, "Failed to configure MAG pulse duration");

    if (useInterrupt && STATUS_FAIL (Exti_RegisterDataReady (pDev, pSignal, GPIO_MODE_IT_RISING))) {
        goto error;
    }

    // After the EXTI, so the first edge has somewhere to go.
    GOTO_IF (MagTrigger (pMag) != eSTATUS_SUCCESS, error, "Failed to start MAG measurement");

    LOG_INFO ("Successfully initialized MAG");
    return eSTATUS_SUCCESS;

error:
    memset (pMag, 0, sizeof (Ist8310_t));
    return eSTATUS_FAILURE;
}

STATIC eSTATUS_t Ist8310_Read (void* ctx, bool forcePolling, MagData_t* pOutData) {

    FJ_UNUSED (forcePolling);
    Ist8310_t* pMag = (Ist8310_t*)ctx;
    if (!pMag || !pOutData) {
        return eSTATUS_NULL_ARG;
    }

    if (Ist8310_IsDataReady (pMag) == false) {
        /* A trigger write that failed, or a measurement lost to a bus error,
         * would otherwise leave the part in stand-by for good. */
        if (++pMag->missedReads >= MISSED_READS_BEFORE_KICK) {
            pMag->missedReads = 0U;
            (void)MagTrigger (pMag);
        }
        return eSTATUS_BUSY;
    }
    pMag->missedReads = 0U;

    uint8_t raw[DATA_LEN] = { 0 };
    eSTATUS_t status      = I2cDev_ReadRegister (&pMag->i2cDev, IST8310_REG_DATA_X_L, raw, DATA_LEN);
    (void)MagTrigger (pMag);
    if (status != eSTATUS_SUCCESS) {
        LOG_ERROR ("Failed to read MAG data registers");
        return status;
    }

    int16_t const x = (int16_t)(((uint16_t)raw[1] << 8U) | raw[0]);
    int16_t const y = (int16_t)(((uint16_t)raw[3] << 8U) | raw[2]);
    int16_t const z = (int16_t)(((uint16_t)raw[5] << 8U) | raw[4]);

    /*
     * The datasheet's axes (section 2.2) are LEFT-handed: from the top, with
     * pin 1 at the top left, X runs right, Y runs down the pin 1-4 edge, and Z
     * comes up out of the top face. eSensorAlign_t cannot express a reflection,
     * so it is undone here, as mmc5983.c does for its part. Negating Y keeps Z
     * out of the top face, like the BMI323. NOT yet confirmed on a board;
     * IST8310_ALIGN is measured against this.
     */
    pOutData->field.x = (float)x * MAG_UT_PER_COUNT;
    pOutData->field.y = -(float)y * MAG_UT_PER_COUNT;
    pOutData->field.z = (float)z * MAG_UT_PER_COUNT;
    return eSTATUS_SUCCESS;
}

eSTATUS_t Ist8310_Init (SerialDeviceDesc_t const* pDev, MagDriver_t* pOutDriver) {

    if (!pDev || !pOutDriver) {
        return eSTATUS_NULL_ARG;
    }

    /* Do not memset pOutDriver: cfg is the caller's input. */
    pOutDriver->ctx = Allocate (sizeof (Ist8310_t));
    if (!pOutDriver->ctx) {
        return eSTATUS_FAILURE;
    }
    pOutDriver->Read        = Ist8310_Read;
    pOutDriver->IsDataReady = Ist8310_IsDataReady;

    Ist8310_t* pMag = (Ist8310_t*)pOutDriver->ctx;
    memset (pMag, 0, sizeof (Ist8310_t));

    return Ist8310_HwInit (pDev, &pOutDriver->cfg.signal, pMag);
}
