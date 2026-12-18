#include "fake_regs.h"

#include "drivers/bus/i2c.h"
#include "drivers/bus/spi.h"
#include "drivers/io/exti.h"

#include "unity/unity.h"

#include <string.h>

uint8_t g_FakeRegs[256][FAKE_REG_BYTES];
FakeWrite_t g_FakeWrites[FAKE_MAX_WRITES];
uint32_t g_FakeWriteCount;

/* Any non-NULL bus: drivers check pBus to tell a device that came up. */
static I2cBus_t s_I2cBus;
static SpiBus_t s_SpiBus;

void FakeRegs_Reset (void) {

    memset (g_FakeRegs, 0, sizeof (g_FakeRegs));
    memset (g_FakeWrites, 0, sizeof (g_FakeWrites));
    g_FakeWriteCount = 0U;
}

int32_t FakeRegs_LastWrite (uint8_t reg) {

    for (int32_t i = (int32_t)g_FakeWriteCount - 1; i >= 0; --i) {
        if (g_FakeWrites[i].reg == reg) {
            return i;
        }
    }
    return -1;
}

uint32_t FakeRegs_WriteValue (int32_t index) {

    TEST_ASSERT_TRUE_MESSAGE (index >= 0, "register never written");
    FakeWrite_t const* pW = &g_FakeWrites[index];
    if (pW->size == 1U) {
        return pW->data[0];
    }
    TEST_ASSERT_EQUAL_UINT16 (2U, pW->size);
    return ((uint32_t)pW->data[0] << 8U) | pW->data[1];
}

static eSTATUS_t FakeWrite (uint8_t reg, uint8_t const* pData, uint16_t size) {

    TEST_ASSERT_LESS_THAN_UINT32 (FAKE_MAX_WRITES, g_FakeWriteCount);
    TEST_ASSERT_LESS_OR_EQUAL_UINT16 (FAKE_REG_BYTES, size);
    FakeWrite_t* pW = &g_FakeWrites[g_FakeWriteCount++];
    pW->reg         = reg;
    pW->size        = size;
    memcpy (pW->data, pData, size);
    return eSTATUS_SUCCESS;
}

static eSTATUS_t FakeRead (uint8_t reg, uint8_t* pOut, uint16_t size) {

    TEST_ASSERT_LESS_OR_EQUAL_UINT16 (FAKE_REG_BYTES, size);
    memcpy (pOut, g_FakeRegs[reg], size);
    return eSTATUS_SUCCESS;
}

eSTATUS_t I2cDev_Init (SerialDeviceDesc_t const* pDesc, I2cDev_t* pOutDev) {
    pOutDev->pBus = &s_I2cBus;
    pOutDev->desc = *pDesc;
    return eSTATUS_SUCCESS;
}

eSTATUS_t I2cDev_WriteRegister (I2cDev_t* pDev, uint8_t reg, uint8_t const* pData, uint16_t size) {
    (void)pDev;
    return FakeWrite (reg, pData, size);
}

eSTATUS_t I2cDev_ReadRegister (I2cDev_t* pDev, uint8_t reg, uint8_t* pOutData, uint16_t size) {
    (void)pDev;
    return FakeRead (reg, pOutData, size);
}

eSTATUS_t SpiDev_Init (SerialDeviceDesc_t const* pDesc, SpiDev_t* pOutDev) {
    (void)pDesc;
    pOutDev->pBus = &s_SpiBus;
    return eSTATUS_SUCCESS;
}

eSTATUS_t SpiDev_WriteRegister (SpiDev_t* pDev, uint8_t reg, uint8_t const* pData, uint16_t size) {
    (void)pDev;
    return FakeWrite (reg, pData, size);
}

eSTATUS_t SpiDev_ReadRegister (SpiDev_t* pDev, uint8_t reg, uint8_t* pOutData, uint16_t size) {
    (void)pDev;
    return FakeRead (reg, pOutData, size);
}

/* Polled: no test here covers the data-ready pin. */
bool Exti_WantsDataReady (SerialDeviceDesc_t const* pDev, DataReadySignal_t const* pSignal) {
    (void)pDev;
    (void)pSignal;
    return false;
}

eSTATUS_t Exti_RegisterDataReady (SerialDeviceDesc_t const* pDev, DataReadySignal_t const* pSignal, uint32_t trigger) {
    (void)pDev;
    (void)pSignal;
    (void)trigger;
    return eSTATUS_SUCCESS;
}
