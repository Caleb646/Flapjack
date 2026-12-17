#include "hal.h"
#include "target.h"

#include "core/core.h"

#include "drivers/bus/i2c.h"

#include "drivers/io/gpio.h"

#include "FreeRTOS.h"
#include "semphr.h"

#include <stdint.h>

/* Long enough for the longest transfer here (a few bytes at ~370 kHz is well
 * under 1 ms), short enough that a part holding the bus costs its task one
 * missed sample rather than a stall. */
#define I2C_TIMEOUT_MS 5U

#define I2C_CREATE(INSTANCE, I2C_NAME)                             \
    {                                                              \
        .id = e##I2C_NAME##_BUS_ID, .handle = { 0 }, .hardware = { \
            .pInstance = (INSTANCE),                               \
            .pScl      = I2C_NAME##_SCL_GPIO_PORT,                 \
            .pSda      = I2C_NAME##_SDA_GPIO_PORT,                 \
            .sclPin    = I2C_NAME##_SCL_GPIO_PIN,                  \
            .sdaPin    = I2C_NAME##_SDA_GPIO_PIN,                  \
            .af        = I2C_NAME##_AF,                            \
        }                                                          \
    }

static I2cBus_t s_I2cBuses[] = {
#if BRD_IS_ENABLED(I2C_1)
    I2C_CREATE (I2C1, I2C_1),
#endif
#if BRD_IS_ENABLED(I2C_2)
    I2C_CREATE (I2C2, I2C_2),
#endif
};

/* An empty array is a GNU extension that ARRAY_SIZE reads as 0, which is what
 * a board with no I2C wants. The count is a variable, not the macro, because a
 * literal 0 in the loops below trips -Wtype-limits on those boards. */
static StaticSemaphore_t s_BusLockBuffers[ARRAY_SIZE (s_I2cBuses)];
static uint32_t const s_NumI2cBuses = ARRAY_SIZE (s_I2cBuses);

static I2cBus_t* I2c_GetBusById (eBUS_ID_t busId) {

    for (uint32_t i = 0; i < s_NumI2cBuses; ++i) {
        if (s_I2cBuses[i].id == busId) {
            return &s_I2cBuses[i];
        }
    }
    return NULL;
}

/*
 * TIMINGR for fast mode (400 kHz max), worked out from the kernel clock rather
 * than taken from CubeMX, which only ever gives a constant for one clock tree.
 * Limits are UM10204 Table 10, register meanings RM0433 "I2C timings":
 *
 *   tLOW >= 1.3 us   -> SCLL   = 1.4 us
 *   tHIGH >= 0.6 us  -> SCLH   = 0.8 us
 *   tSU;DAT >= 100 ns after a rise of up to 300 ns -> SCLDEL = 400 ns
 *   data held past SCL's fall, and well inside tVD;DAT 0.9 us -> SDADEL = 200 ns
 *
 * The clock comes out near 370 kHz once the sync delays and rise time are added
 * to SCLL + SCLH, inside the limit with no tuning against the real bus.
 */
static uint32_t I2c_FastModeTiming (uint32_t kernelHz) {

    uint32_t presc = ((kernelHz + 9999999U) / 10000000U) - 1U; // tPRESC >= 100 ns
    if (presc > 15U) {
        presc = 15U;
    }
    uint32_t const tPrescNs = (uint32_t)(((uint64_t)(presc + 1U) * 1000000000ULL) / kernelHz);

#define I2C_TICKS(NS) (((NS) + tPrescNs - 1U) / tPrescNs)
    uint32_t const scll   = I2C_TICKS (1400U) - 1U;
    uint32_t const sclh   = I2C_TICKS (800U) - 1U;
    uint32_t const scldel = I2C_TICKS (400U) - 1U;
    uint32_t const sdadel = I2C_TICKS (200U);
#undef I2C_TICKS

    return (presc << I2C_TIMINGR_PRESC_Pos) | (scldel << I2C_TIMINGR_SCLDEL_Pos) |
           (sdadel << I2C_TIMINGR_SDADEL_Pos) | (sclh << I2C_TIMINGR_SCLH_Pos) | (scll << I2C_TIMINGR_SCLL_Pos);
}

/*
 * A reset in the middle of a read (a debugger halt, a watchdog) can leave a
 * slave driving SDA low, waiting for clocks that will never come, and the
 * peripheral then sees the bus busy forever. Up to nine clocks walk the slave
 * through the rest of its byte until it lets go, and a STOP puts it back to
 * idle (UM10204 3.1.16).
 */
static void I2c_RecoverBus (I2cHardware_t const* pHw) {

    GPIO_InitTypeDef gpioInit = { 0 };
    gpioInit.Mode             = GPIO_MODE_OUTPUT_OD;
    gpioInit.Pull             = GPIO_NOPULL;
    gpioInit.Speed            = GPIO_SPEED_FREQ_LOW;
    gpioInit.Pin              = pHw->sclPin;
    HAL_GPIO_WritePin (pHw->pScl, pHw->sclPin, GPIO_PIN_SET);
    HAL_GPIO_Init (pHw->pScl, &gpioInit);
    gpioInit.Pin = pHw->sdaPin;
    HAL_GPIO_WritePin (pHw->pSda, pHw->sdaPin, GPIO_PIN_SET);
    HAL_GPIO_Init (pHw->pSda, &gpioInit);

    for (uint32_t i = 0; (i < 9U) && (HAL_GPIO_ReadPin (pHw->pSda, pHw->sdaPin) == GPIO_PIN_RESET); ++i) {
        HAL_GPIO_WritePin (pHw->pScl, pHw->sclPin, GPIO_PIN_RESET);
        DelayMicroseconds (5);
        HAL_GPIO_WritePin (pHw->pScl, pHw->sclPin, GPIO_PIN_SET);
        DelayMicroseconds (5);
    }

    HAL_GPIO_WritePin (pHw->pSda, pHw->sdaPin, GPIO_PIN_RESET);
    DelayMicroseconds (5);
    HAL_GPIO_WritePin (pHw->pSda, pHw->sdaPin, GPIO_PIN_SET);
    DelayMicroseconds (5);
}

eSTATUS_t I2c_InitSystem (void) {

    if (s_NumI2cBuses == 0U) {
        return eSTATUS_SUCCESS;
    }

    /* I2C123SEL is left at its reset value, rcc_pclk1; Platform_Init does not
     * move it. HAL_RCCEx_GetPeriphCLKFreq has no case for it, so read PCLK1. */
    __HAL_RCC_I2C1_CLK_ENABLE ();
    __HAL_RCC_I2C2_CLK_ENABLE ();
    uint32_t const timing = I2c_FastModeTiming (HAL_RCC_GetPCLK1Freq ());

    for (uint32_t i = 0; i < s_NumI2cBuses; ++i) {

        I2cHardware_t const* pHw = &s_I2cBuses[i].hardware;
        GPIO_ENABLE_CLOCK (pHw->pScl);
        GPIO_ENABLE_CLOCK (pHw->pSda);
        I2c_RecoverBus (pHw);

        // The board carries the pull-ups.
        GPIO_InitTypeDef gpioInit = { 0 };
        gpioInit.Mode             = GPIO_MODE_AF_OD;
        gpioInit.Pull             = GPIO_NOPULL;
        gpioInit.Speed            = GPIO_SPEED_FREQ_LOW;
        gpioInit.Alternate        = pHw->af;
        gpioInit.Pin              = pHw->sclPin;
        HAL_GPIO_Init (pHw->pScl, &gpioInit);
        gpioInit.Pin = pHw->sdaPin;
        HAL_GPIO_Init (pHw->pSda, &gpioInit);

        I2C_HandleTypeDef* pHandle    = &s_I2cBuses[i].handle;
        pHandle->Instance             = pHw->pInstance;
        pHandle->Init.Timing          = timing;
        pHandle->Init.OwnAddress1     = 0U;
        pHandle->Init.AddressingMode  = I2C_ADDRESSINGMODE_7BIT;
        pHandle->Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
        pHandle->Init.OwnAddress2     = 0U;
        pHandle->Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
        pHandle->Init.NoStretchMode   = I2C_NOSTRETCH_DISABLE;
        if (HAL_I2C_Init (pHandle) != HAL_OK) {
            return eSTATUS_FAILURE;
        }

        s_I2cBuses[i].lock = xSemaphoreCreateMutexStatic (&s_BusLockBuffers[i]);
        if (!s_I2cBuses[i].lock) {
            return eSTATUS_FAILURE;
        }
    }

    // See the end of Spi_InitSystem: a FreeRTOS object created before the scheduler leaves interrupts masked.
    portENABLE_INTERRUPTS ();

    return eSTATUS_SUCCESS;
}

eSTATUS_t I2cDev_Init (SerialDeviceDesc_t const* pDesc, I2cDev_t* pOutDev) {

    if (!pDesc || !pOutDev) {
        return eSTATUS_NULL_ARG;
    }

    I2cBus_t* pBus = BUS_ID_IS_I2C (pDesc->busId) ? I2c_GetBusById (pDesc->busId) : NULL;
    if (!pBus) {
        LOG_ERROR ("%s: not on an enabled I2C bus", pDesc->name);
        return eSTATUS_FAILURE;
    }

    pOutDev->desc = *pDesc;
    pOutDev->pBus = pBus;
    return eSTATUS_SUCCESS;
}

eSTATUS_t I2cDev_WriteRegister (I2cDev_t* pDev, uint8_t reg, uint8_t const* pData, uint16_t size) {

    (void)xSemaphoreTake ((SemaphoreHandle_t)pDev->pBus->lock, portMAX_DELAY);
    // HAL's prototype lacks the const; it only reads the buffer.
    HAL_StatusTypeDef const status =
    HAL_I2C_Mem_Write (&pDev->pBus->handle, (uint16_t)(pDev->desc.i2c.address << 1U), reg, I2C_MEMADD_SIZE_8BIT,
                       (uint8_t*)(uintptr_t)pData, size, I2C_TIMEOUT_MS);
    (void)xSemaphoreGive ((SemaphoreHandle_t)pDev->pBus->lock);

    return (status == HAL_OK) ? eSTATUS_SUCCESS : eSTATUS_BUS_ERROR;
}

eSTATUS_t I2cDev_ReadRegister (I2cDev_t* pDev, uint8_t reg, uint8_t* pOutData, uint16_t size) {

    (void)xSemaphoreTake ((SemaphoreHandle_t)pDev->pBus->lock, portMAX_DELAY);
    HAL_StatusTypeDef const status = HAL_I2C_Mem_Read (&pDev->pBus->handle, (uint16_t)(pDev->desc.i2c.address << 1U), reg,
                                                       I2C_MEMADD_SIZE_8BIT, pOutData, size, I2C_TIMEOUT_MS);
    (void)xSemaphoreGive ((SemaphoreHandle_t)pDev->pBus->lock);

    return (status == HAL_OK) ? eSTATUS_SUCCESS : eSTATUS_BUS_ERROR;
}
