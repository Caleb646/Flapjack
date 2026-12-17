/*
 * BMP581 barometer backend, on SPI. On V4 it is alone on SPI5
 * (target/flapjack_v4/flapjack_v4.h).
 * Facts are from Bosch datasheet BST-BMP581-DS004-13.
 *
 * Normal mode at 50 Hz (ODR code 0x0F) with pressure oversampling 16x and
 * temperature 1x: 10.4 + 1.0 ms of conversion in the 20 ms period, and 0.21 Pa
 * RMS (Tables 4, 7 and 9). Pressure goes through an IIR coefficient of 3 to
 * match the BMP390 on V1. Unlike the BMP390 the part compensates internally,
 * so there is no calibration to read and no polynomial to run.
 *
 * Read checks data-ready once and reports eSTATUS_BUSY when no new sample has
 * arrived, the contract bmp390.c set.
 */

#include "hal.h"
#include "target.h"

#include "core/core.h"

#include "drivers/bus/spi.h"

#include "drivers/baro/barodrv.h"

#include "drivers/io/exti.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#define BMP581_CHIP_ID          0x50U
#define BMP581_CMD_SOFT_RESET   0xB6U

#define BMP581_REG_CHIP_ID      0x01U
#define BMP581_REG_INT_CONFIG   0x14U
#define BMP581_REG_INT_SOURCE   0x15U
#define BMP581_REG_TEMP_XLSB    0x1DU
#define BMP581_REG_INT_STATUS   0x27U
#define BMP581_REG_STATUS       0x28U
#define BMP581_REG_DSP_CONFIG   0x30U
#define BMP581_REG_DSP_IIR      0x31U
#define BMP581_REG_OSR_CONFIG   0x36U
#define BMP581_REG_ODR_CONFIG   0x37U
#define BMP581_REG_OSR_EFF      0x38U
#define BMP581_REG_CMD          0x7EU

// INT_STATUS, cleared by reading it
#define BMP581_INT_DRDY         (1U << 0U)
#define BMP581_INT_POR          (1U << 4U)

// STATUS
#define BMP581_STATUS_NVM_RDY   (1U << 1U)
#define BMP581_STATUS_NVM_ERR   (1U << 2U)

/* INT_CONFIG: pulsed (bit 0 clear), so nothing has to read INT_STATUS to
 * re-arm the pin; active high; push-pull (bit 2 clear); enabled. The top
 * nibble keeps its reset drive strength, 3. */
#define BMP581_INT_POL_HIGH     (1U << 1U)
#define BMP581_INT_EN           (1U << 3U)
#define BMP581_INT_PAD_DRV      (3U << 4U)

#define BMP581_INT_SRC_DRDY     (1U << 0U)

/* DSP_CONFIG: keep comp_pt_en at its reset 0b11 (both compensated) and set
 * shdw_sel_iir_p, without which the data registers hold the pressure from
 * BEFORE the IIR filter. */
#define BMP581_DSP_COMP_PT      (3U << 0U)
#define BMP581_DSP_SHDW_IIR_P   (1U << 5U)

// DSP_IIR: set_iir_p in bits 5:3; code 2 is coefficient 3.
#define BMP581_IIR_P_COEF_3     (2U << 3U)

// OSR_CONFIG: osr_t bits 2:0, osr_p bits 5:3, each 2^code.
#define BMP581_OSR_T_X1         (0U << 0U)
#define BMP581_OSR_P_X16        (4U << 3U)
#define BMP581_PRESS_EN         (1U << 6U)

/* ODR_CONFIG: pwr_mode bits 1:0, odr bits 6:2. deep_dis keeps the part out of
 * deep standby, whose wake-up costs a millisecond more on every reconfigure. */
#define BMP581_MODE_STANDBY     0U
#define BMP581_MODE_NORMAL      1U
#define BMP581_ODR_50_HZ        (0x0FU << 2U)
#define BMP581_DEEP_DIS         (1U << 7U)

#define BMP581_ODR_IS_VALID     (1U << 7U) // OSR_EFF

#define DATA_LEN                6U // temperature then pressure, each 24 bits LSB first

#define POWERUP_US              2000U // t_powup and t_soft_res are both 2 ms max
#define RECONF_US               4000U // t_reconf, 4 ms max from deep standby

typedef struct Bmp581_s {
    SpiDev_t spiDev;
} Bmp581_t;

STATIC eSTATUS_t BaroRead (Bmp581_t* pBaro, uint8_t reg, uint8_t* pData, uint16_t size) {

    eSTATUS_t status = SpiDev_ReadRegister (&pBaro->spiDev, reg, pData, size);
    DelayMicroseconds (2); // INT_CONFIG wants 1 us of CSB idle between accesses
    return status;
}

STATIC eSTATUS_t BaroWrite (Bmp581_t* pBaro, uint8_t reg, uint8_t value) {

    eSTATUS_t status = SpiDev_WriteRegister (&pBaro->spiDev, reg, &value, 1U);
    DelayMicroseconds (2);
    return status;
}

/* The part comes out of power-up and soft reset listening for I2C. One SPI
 * access with 16 clocks moves it to SPI, and what that access reads is
 * garbage (section 5.1). */
STATIC void BaroSelectSpi (Bmp581_t* pBaro) {

    uint8_t discard = 0U;
    (void)BaroRead (pBaro, BMP581_REG_CHIP_ID, &discard, 1U);
}

STATIC bool Bmp581_IsDataReady (void* ctx) {

    Bmp581_t* pBaro = (Bmp581_t*)ctx;
    if (!pBaro) {
        return false;
    }

    uint8_t intStatus = 0U;
    if (BaroRead (pBaro, BMP581_REG_INT_STATUS, &intStatus, 1U) != eSTATUS_SUCCESS) {
        LOG_ERROR ("Failed to read BARO interrupt status register");
        return false;
    }
    return (intStatus & BMP581_INT_DRDY) > 0U;
}

STATIC eSTATUS_t Bmp581_HwInit (SerialDeviceDesc_t const* pDev, DataReadySignal_t const* pSignal, Bmp581_t* pBaro) {

    bool const useInterrupt = Exti_WantsDataReady (pDev, pSignal);

    if (SpiDev_Init (pDev, &pBaro->spiDev) != eSTATUS_SUCCESS) {
        LOG_ERROR ("Failed to initialize SPI device for BARO");
        return eSTATUS_FAILURE;
    }

    DelayMicroseconds (POWERUP_US);
    BaroSelectSpi (pBaro);
    GOTO_IF (BaroWrite (pBaro, BMP581_REG_CMD, BMP581_CMD_SOFT_RESET) != eSTATUS_SUCCESS, error, "Failed to soft reset BARO");
    DelayMicroseconds (POWERUP_US);
    BaroSelectSpi (pBaro);

    uint8_t chipId = 0U;
    GOTO_IF (BaroRead (pBaro, BMP581_REG_CHIP_ID, &chipId, 1U) != eSTATUS_SUCCESS, error, "Failed to read BARO chip ID");
    GOTO_IF (chipId != BMP581_CHIP_ID, error, "Invalid BARO chip ID");

    // The post-power-up checks of section 4.3.9.
    uint8_t status = 0U;
    GOTO_IF (BaroRead (pBaro, BMP581_REG_STATUS, &status, 1U) != eSTATUS_SUCCESS, error, "Failed to read BARO status");
    GOTO_IF ((status & (BMP581_STATUS_NVM_RDY | BMP581_STATUS_NVM_ERR)) != BMP581_STATUS_NVM_RDY, error, "BARO NVM not ready");
    uint8_t intStatus = 0U;
    GOTO_IF (BaroRead (pBaro, BMP581_REG_INT_STATUS, &intStatus, 1U) != eSTATUS_SUCCESS, error, "Failed to read BARO interrupt status");
    GOTO_IF ((intStatus & BMP581_INT_POR) == 0U, error, "BARO did not report its reset");

    // Configuration registers only take writes in standby, where the reset left the part.
    GOTO_IF (BaroWrite (pBaro, BMP581_REG_DSP_CONFIG, BMP581_DSP_COMP_PT | BMP581_DSP_SHDW_IIR_P) != eSTATUS_SUCCESS, error, "Failed to configure BARO DSP");
    GOTO_IF (BaroWrite (pBaro, BMP581_REG_DSP_IIR, BMP581_IIR_P_COEF_3) != eSTATUS_SUCCESS, error, "Failed to configure BARO IIR filter");
    GOTO_IF (BaroWrite (pBaro, BMP581_REG_OSR_CONFIG, BMP581_PRESS_EN | BMP581_OSR_P_X16 | BMP581_OSR_T_X1) != eSTATUS_SUCCESS, error, "Failed to configure BARO oversampling");
    GOTO_IF (BaroWrite (pBaro, BMP581_REG_ODR_CONFIG, BMP581_DEEP_DIS | BMP581_ODR_50_HZ | BMP581_MODE_STANDBY) != eSTATUS_SUCCESS, error, "Failed to configure BARO output data rate");

    /* drdy is enabled as a source either way, because INT_STATUS is where
     * IsDataReady looks. Only the pin depends on the caller. */
    GOTO_IF (BaroWrite (pBaro, BMP581_REG_INT_SOURCE, BMP581_INT_SRC_DRDY) != eSTATUS_SUCCESS, error, "Failed to configure BARO interrupt source");
    if (useInterrupt) {
        uint8_t const intConfig = BMP581_INT_PAD_DRV | BMP581_INT_EN | BMP581_INT_POL_HIGH;
        GOTO_IF (BaroWrite (pBaro, BMP581_REG_INT_CONFIG, intConfig) != eSTATUS_SUCCESS, error, "Failed to configure BARO interrupt output");
    }

    // Last, so the rate settings above are in place when conversions start.
    GOTO_IF (BaroWrite (pBaro, BMP581_REG_ODR_CONFIG, BMP581_DEEP_DIS | BMP581_ODR_50_HZ | BMP581_MODE_NORMAL) != eSTATUS_SUCCESS, error, "Failed to enable BARO measurement");

    /* An OSR the ODR cannot fit is not refused: the part quietly drops to 2x/2x
     * and clears odr_is_valid (section 4.3.4). */
    DelayMicroseconds (RECONF_US);
    uint8_t osrEff = 0U;
    GOTO_IF (BaroRead (pBaro, BMP581_REG_OSR_EFF, &osrEff, 1U) != eSTATUS_SUCCESS, error, "Failed to read BARO effective OSR");
    GOTO_IF ((osrEff & BMP581_ODR_IS_VALID) == 0U, error, "BARO rejected its OSR/ODR pair");

    // An active-high pulse; see BMP581_INT_POL_HIGH.
    if (useInterrupt && STATUS_FAIL (Exti_RegisterDataReady (pDev, pSignal, GPIO_MODE_IT_RISING))) {
        goto error;
    }

    LOG_INFO ("Successfully initialized BARO");
    return eSTATUS_SUCCESS;

error:
    memset (pBaro, 0, sizeof (Bmp581_t));
    return eSTATUS_FAILURE;
}

STATIC eSTATUS_t Bmp581_Read (void* ctx, bool forcePolling, BaroData_t* pOutData) {

    FJ_UNUSED (forcePolling);
    Bmp581_t* pBaro = (Bmp581_t*)ctx;
    if (!pBaro || !pOutData) {
        return eSTATUS_NULL_ARG;
    }

    // See bmp390.c: a sample returned twice would double its gain in Nav_Update.
    if (Bmp581_IsDataReady (pBaro) == false) {
        return eSTATUS_BUSY;
    }

    // One burst: the part shadows the data registers only for one read (section 4.5.1).
    uint8_t raw[DATA_LEN] = { 0 };
    eSTATUS_t status      = BaroRead (pBaro, BMP581_REG_TEMP_XLSB, raw, DATA_LEN);
    if (status != eSTATUS_SUCCESS) {
        LOG_ERROR ("Failed to read BARO data registers");
        return status;
    }

    // Temperature is signed with 16 fractional bits; shift up and back down to sign-extend the 24.
    int32_t const rawTemp   = (int32_t)(((uint32_t)raw[2] << 24U) | ((uint32_t)raw[1] << 16U) | ((uint32_t)raw[0] << 8U)) / 256;
    uint32_t const rawPress = ((uint32_t)raw[5] << 16U) | ((uint32_t)raw[4] << 8U) | raw[3];

    pOutData->temperatureC = (float)rawTemp * 0x1p-16f;
    pOutData->pressurePa   = (float)rawPress * 0x1p-6f;
    return eSTATUS_SUCCESS;
}

eSTATUS_t Bmp581_Init (SerialDeviceDesc_t const* pDev, BaroDriver_t* pOutDriver) {

    if (!pDev || !pOutDriver) {
        return eSTATUS_NULL_ARG;
    }

    /* Do not memset pOutDriver: cfg is the caller's input. */
    pOutDriver->ctx = Allocate (sizeof (Bmp581_t));
    if (!pOutDriver->ctx) {
        return eSTATUS_FAILURE;
    }
    pOutDriver->Read        = Bmp581_Read;
    pOutDriver->IsDataReady = Bmp581_IsDataReady;

    Bmp581_t* pBaro = (Bmp581_t*)pOutDriver->ctx;
    memset (pBaro, 0, sizeof (Bmp581_t));

    return Bmp581_HwInit (pDev, &pOutDriver->cfg.signal, pBaro);
}
