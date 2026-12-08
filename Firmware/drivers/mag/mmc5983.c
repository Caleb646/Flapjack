/*
 * MMC5983MA magnetometer backend. Sits on SPI5, sharing the bus with the
 * barometer on its own NSS (target/flapjack_v1/flapjack_v1.h).
 *
 * The part runs in continuous measurement mode at 100 Hz, so Read never waits
 * on it. Read checks MEAS_M_DONE once and reports eSTATUS_BUSY when no new
 * sample has arrived.
 *
 * The die runs at 100 Hz because that is also the rate the consumer wants.
 * Heading changes slowly and Mag_Task needs nothing faster. The 1000 Hz this
 * driver used to run gained nothing, and nine reads in ten were wasted on the
 * SPI5 bus that the barometer shares. 100 Hz also makes MEAS_M_DONE usable as a
 * wake source once SPI5 access is mutually exclusive; see the note in
 * mag_task.c.
 *
 * Continuous mode is also why there is no one-shot TM_M trigger here. This
 * driver used to fire one per read and then wait out the conversion. That
 * duplicated work the part already does on its own clock, and it spent the
 * wait hammering the SPI bus the barometer shares.
 */

#include "hal.h"
#include "target.h"

#include "core/core.h"

#include "drivers/bus/spi.h"

#include "drivers/io/exti.h"

#include "drivers/mag/magdrv.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#if defined(MAG_SPI_BUS_ID)

#define MMC5983_PROD_ID        0x30U

#define MMC5983_REG_X_OUT_0    0x00U
#define MMC5983_REG_STATUS     0x08U
#define MMC5983_REG_INT_CTRL_0 0x09U
#define MMC5983_REG_INT_CTRL_1 0x0AU
#define MMC5983_REG_INT_CTRL_2 0x0BU
#define MMC5983_REG_PROD_ID    0x2FU

// STATUS
#define MMC5983_MEAS_M_DONE    (1U << 0U)

// INT_CTRL_0
#define MMC5983_INT_MDONE_EN   (1U << 2U)
#define MMC5983_AUTO_SR_EN     (1U << 5U)

// INT_CTRL_1
#define MMC5983_BW0            (1U << 0U)
#define MMC5983_BW1            (1U << 1U)
#define MMC5983_SW_RST         (1U << 7U)

// INT_CTRL_2
#define MMC5983_CM_FREQ_0      (1U << 0U)
#define MMC5983_CM_FREQ_1      (1U << 1U)
#define MMC5983_CM_FREQ_2      (1U << 2U)
#define MMC5983_CMM_EN         (1U << 3U)
#define MMC5983_PRD_SET_0      (1U << 4U)
#define MMC5983_PRD_SET_1      (1U << 5U)
#define MMC5983_PRD_SET_2      (1U << 6U)
#define MMC5983_EN_PRD_SET     (1U << 7U)

#define DATA_LEN               7U // X/Y/Z high and low bytes, then one byte holding the low 2 bits of each axis

// Output is 18-bit unsigned with zero field at mid-scale.
#define MAG_SIGNED_POS_MAX     (1U << 17U)
// 16384 counts/G in 18-bit mode (datasheet), and 1 G = 100 uT.
#define MAG_UT_PER_COUNT       (100.0F / 16384.0F)

#define RESET_SETTLE_US        15000U // 10 ms reset time + 5 ms margin

typedef struct Mmc5983_s {
    SpiDev_t spiDev;
} Mmc5983_t;

STATIC eSTATUS_t MagRead (Mmc5983_t* pMag, uint8_t reg, uint8_t* pData, uint16_t size) {

    eSTATUS_t status = SpiDev_ReadRegister (&pMag->spiDev, reg, pData, size);
    DelayMicroseconds (2);
    return status;
}

STATIC eSTATUS_t MagWrite (Mmc5983_t* pMag, uint8_t reg, uint8_t value) {

    eSTATUS_t status = SpiDev_WriteRegister (&pMag->spiDev, reg, &value, 1U);
    DelayMicroseconds (2);
    return status;
}

STATIC eSTATUS_t MagSoftReset (Mmc5983_t* pMag) {

    eSTATUS_t status = MagWrite (pMag, MMC5983_REG_INT_CTRL_1, MMC5983_SW_RST);
    DelayMicroseconds (RESET_SETTLE_US);
    return status;
}

STATIC Vec3f MagRaw2Microtesla (Vec3u raw) {

    Vec3f output = { 0 };
    output.x     = ((float)raw.x) - (float)MAG_SIGNED_POS_MAX;
    output.y     = ((float)raw.y) - (float)MAG_SIGNED_POS_MAX;
    /*
     * The part's raw axes are MIRRORED (determinant -1); this was measured on
     * the bench. No proper rotation fits the data unless the Earth field points
     * up, which the northern hemisphere rules out. eSensorAlign_t cannot
     * express a reflection, by design, so the reflection is undone here, in the
     * backend that converts the part's output into the project's units. Which
     * axis is the reversed one cannot be observed from outside the part, since
     * any choice gives the same body frame. So z is negated, which leaves die z
     * pointing out of the board's top face, as with the BMI323. MAG_ALIGN is
     * measured against this.
     */
    output.z     = (float)MAG_SIGNED_POS_MAX - ((float)raw.z);
    output.x *= MAG_UT_PER_COUNT;
    output.y *= MAG_UT_PER_COUNT;
    output.z *= MAG_UT_PER_COUNT;
    return output;
}

STATIC bool Mmc5983_IsDataReady (void* ctx) {

    Mmc5983_t* pMag = (Mmc5983_t*)ctx;
    if (!pMag) {
        return false;
    }

    uint8_t status = 0;
    if (MagRead (pMag, MMC5983_REG_STATUS, &status, 1U) != eSTATUS_SUCCESS) {
        LOG_ERROR ("Failed to read MAG status register");
        return false;
    }
    return (status & MMC5983_MEAS_M_DONE) > 0U;
}

STATIC eSTATUS_t Mmc5983_HwInit (Mmc5983_t* pMag, DataReadySignal_t const* pSignal) {

    bool useInterrupt = (pSignal != NULL) && (pSignal->Notify != NULL);

    pMag->spiDev.cfg.busId    = MAG_SPI_BUS_ID;
    pMag->spiDev.cfg.pNssPort = MAG_SPI_NSS_GPIO_PORT;
    pMag->spiDev.cfg.nssPin   = MAG_SPI_NSS_GPIO_PIN;
    if (SpiDev_Init (&pMag->spiDev) != eSTATUS_SUCCESS) {
        LOG_ERROR ("Failed to initialize SPI device for MAG");
        return eSTATUS_FAILURE;
    }

    GOTO_IF (MagSoftReset (pMag) != eSTATUS_SUCCESS, error, "Failed to soft reset MAG");

    uint8_t chipId = 0;
    GOTO_IF (MagRead (pMag, MMC5983_REG_PROD_ID, &chipId, 1U) != eSTATUS_SUCCESS, error, "Failed to read MAG chip ID");
    GOTO_IF (chipId != MMC5983_PROD_ID, error, "Invalid MAG chip ID");

    /* Enable automatic set/reset, which cancels the bridge offset the part
     * accumulates. INT_MDONE_EN is added only when the caller wants interrupts,
     * so a polling caller leaves the INT pin undriven, exactly as before. */
    uint8_t ctrl0 = MMC5983_AUTO_SR_EN;
    if (useInterrupt) {
        ctrl0 |= MMC5983_INT_MDONE_EN;
    }
    GOTO_IF (MagWrite (pMag, MMC5983_REG_INT_CTRL_0, ctrl0) != eSTATUS_SUCCESS, error, "Failed to configure MAG INT_CTRL_0 register");

    /* BW 00 gives an 8 ms measurement and 100 Hz bandwidth. The datasheet
     * quotes the CM_Freq rates "based on the assumption that BW[1:0] = 00", and
     * only the 200 and 1000 Hz rates need a faster setting. 8 ms fits the 10 ms
     * period with room to spare. It is also the right filter for the job.
     * Sampling at 100 Hz through an 800 Hz bandwidth folds wideband noise into
     * the passband, which is what the old 0.5 ms setting did. */
    GOTO_IF (MagWrite (pMag, MMC5983_REG_INT_CTRL_1, 0U) != eSTATUS_SUCCESS, error, "Failed to configure MAG INT_CTRL_1 register");

    /* This must come last. It starts continuous conversions, so the bandwidth
     * and set/reset settings above have to be in place already.
     *
     * CM_FREQ 101 selects 100 Hz. PRD_SET counts MEASUREMENTS, not time, so it
     * has to change with the rate. 0b100 means 250 measurements, which keeps
     * the automatic set/reset near the 2 s interval that the old pair of
     * 1000 Hz and 2000 measurements gave. Leaving it at 2000 would stretch the
     * interval to 20 s and let the bridge offset drift ten times as far between
     * corrections. */
    uint8_t ctrl2 = MMC5983_CM_FREQ_0 | MMC5983_CM_FREQ_2 | MMC5983_CMM_EN;
    ctrl2 |= MMC5983_PRD_SET_2 | MMC5983_EN_PRD_SET;
    GOTO_IF (MagWrite (pMag, MMC5983_REG_INT_CTRL_2, ctrl2) != eSTATUS_SUCCESS, error, "Failed to configure MAG INT_CTRL_2 register");

#if BRD_IS_ENABLED (MAG_INT)
    if (useInterrupt) {
        ExtiConf_t extiConf = {
            .pPort       = BRD_GET_GPIO_PORT (MAG, INT),
            .pin         = BRD_GET_GPIO_PIN (MAG, INT),
            .trigger     = GPIO_MODE_IT_RISING,   // INT_MDONE drives the pin high on a completed measurement
            .pull        = GPIO_NOPULL,
            .irqPriority = pSignal->irqPriority,
            .callback    = pSignal->Notify,
            .ctx         = pSignal->ctx,
        };
        GOTO_IF (Exti_Register (&extiConf) != eSTATUS_SUCCESS, error, "Failed to claim MAG data ready EXTI line");
    }
#else
    if (useInterrupt) {
        LOG_WARN ("Board declares no MAG_INT pin; mag data ready stays polled");
    }
#endif

    LOG_INFO ("Successfully initialized MAG");
    return eSTATUS_SUCCESS;

error:
    memset (pMag, 0, sizeof (Mmc5983_t));
    return eSTATUS_FAILURE;
}

STATIC eSTATUS_t Mmc5983_Read (void* ctx, bool forcePolling, MagData_t* pOutData) {

    FJ_UNUSED (forcePolling);
    Mmc5983_t* pMag = (Mmc5983_t*)ctx;
    if (!pMag || !pOutData) {
        return eSTATUS_NULL_ARG;
    }

    // Check data-ready once, without waiting. Reporting BUSY rather than
    // re-reading stops a sample from being published twice. bmp390.c follows
    // the same contract.
    if (Mmc5983_IsDataReady (pMag) == false) {
        return eSTATUS_BUSY;
    }

    // Read everything in one burst. The low two bits of all three axes share the
    // seventh byte, so reading it separately can pair them with a different
    // measurement.
    uint8_t raw[DATA_LEN] = { 0 };
    eSTATUS_t status      = MagRead (pMag, MMC5983_REG_X_OUT_0, raw, DATA_LEN);
    if (status != eSTATUS_SUCCESS) {
        LOG_ERROR ("Failed to read MAG data registers");
        return status;
    }

    uint32_t x1 = raw[0], x2 = raw[1];
    uint32_t y1 = raw[2], y2 = raw[3];
    uint32_t z1 = raw[4], z2 = raw[5];
    uint32_t xyz = raw[6];

    Vec3u rawField = { 0 };
    rawField.x     = (((x1 << 8U) | x2) << 2U) | (xyz >> 6U);
    rawField.y     = (((y1 << 8U) | y2) << 2U) | ((xyz >> 4U) & 0x3U);
    rawField.z     = (((z1 << 8U) | z2) << 2U) | ((xyz >> 2U) & 0x3U);

    pOutData->field = MagRaw2Microtesla (rawField);

    return eSTATUS_SUCCESS;
}

eSTATUS_t MagDrv_Init (MagDriver_t* pOutDriver) {

    if (!pOutDriver) {
        return eSTATUS_NULL_ARG;
    }

    /* Do not memset pOutDriver. cfg is the caller's input and lives in the same
     * struct, so clearing it here would erase what this function is reading. */
    pOutDriver->ctx = Allocate (sizeof (Mmc5983_t));
    if (!pOutDriver->ctx) {
        return eSTATUS_FAILURE;
    }
    pOutDriver->Read        = Mmc5983_Read;
    pOutDriver->IsDataReady = Mmc5983_IsDataReady;

    Mmc5983_t* pMag = (Mmc5983_t*)pOutDriver->ctx;
    memset (pMag, 0, sizeof (Mmc5983_t));

    return Mmc5983_HwInit (pMag, &pOutDriver->cfg.signal);
}

#else // board declares no magnetometer wiring

eSTATUS_t MagDrv_Init (MagDriver_t* pOutDriver) {

    FJ_UNUSED (pOutDriver);
    return eSTATUS_UNSUPPORTED;
}

#endif // MAG_SPI_BUS_ID
