/*
 * BMP581 barometer driver (drivers/baro/bmp581.c) against register contents on
 * a fake SPI bus (stubs/fake_regs.c).
 *
 * The data registers below are encoded as the datasheet (BST-BMP581-DS004,
 * section 7) and the SIL's model (Scripts/renode/BMP581.cs) both give them:
 * temperature first, signed 24-bit with 16 fractional bits, then pressure,
 * unsigned 24-bit with 6, each least significant byte first.
 */

#include "drivers/baro/barodrv.h"

#include "fake_regs.h"
#include "unity/unity.h"

#include <string.h>

#ifndef UNIT_TEST
#error "UNIT_TEST should be defined in this file"
#endif

#define REG_CHIP_ID    0x01U
#define REG_INT_CONFIG 0x14U
#define REG_INT_SOURCE 0x15U
#define REG_TEMP_XLSB  0x1DU
#define REG_INT_STATUS 0x27U
#define REG_STATUS     0x28U
#define REG_DSP_CONFIG 0x30U
#define REG_DSP_IIR    0x31U
#define REG_OSR_CONFIG 0x36U
#define REG_ODR_CONFIG 0x37U
#define REG_OSR_EFF    0x38U
#define REG_CMD        0x7EU

#define INT_DRDY       0x01U
#define INT_POR        0x10U

static SerialDeviceDesc_t s_Desc;
static BaroDriver_t s_Drv;

/* A part fresh out of reset: NVM ready, the POR flag up, and an OSR/ODR pair it
 * accepted. */
void setUp (void) {
    FakeRegs_Reset ();
    memset (&s_Drv, 0, sizeof (s_Drv));
    g_FakeRegs[REG_CHIP_ID][0]    = 0x50U;
    g_FakeRegs[REG_STATUS][0]     = 0x02U; // NVM_RDY
    g_FakeRegs[REG_INT_STATUS][0] = INT_POR;
    g_FakeRegs[REG_OSR_EFF][0]    = 0x80U; // odr_is_valid
}

void tearDown (void) {
}

static void Init (void) {
    TEST_ASSERT_EQUAL (eSTATUS_SUCCESS, Bmp581_Init (&s_Desc, &s_Drv));
}

void test_Init_ConfiguresAndStartsNormalModeLast (void) {
    Init ();

    TEST_ASSERT_EQUAL_HEX8 (0xB6U, FakeRegs_WriteValue (FakeRegs_LastWrite (REG_CMD))); // soft reset
    // comp_pt_en 0b11, and shdw_sel_iir_p (bit 5) so the data registers are filtered.
    TEST_ASSERT_EQUAL_HEX8 (0x23U, FakeRegs_WriteValue (FakeRegs_LastWrite (REG_DSP_CONFIG)));
    // set_iir_p (bits 5:3) code 2: coefficient 3.
    TEST_ASSERT_EQUAL_HEX8 (0x10U, FakeRegs_WriteValue (FakeRegs_LastWrite (REG_DSP_IIR)));
    // press_en (bit 6), osr_p code 4 (16x) in bits 5:3, osr_t code 0 (1x).
    TEST_ASSERT_EQUAL_HEX8 (0x60U, FakeRegs_WriteValue (FakeRegs_LastWrite (REG_OSR_CONFIG)));
    TEST_ASSERT_EQUAL_HEX8 (INT_DRDY, FakeRegs_WriteValue (FakeRegs_LastWrite (REG_INT_SOURCE)));
    TEST_ASSERT_EQUAL_INT32 (-1, FakeRegs_LastWrite (REG_INT_CONFIG)); // polled: no pin

    // deep_dis (bit 7), odr 0x0F = 50 Hz in bits 6:2, pwr_mode 1 = normal. Last,
    // because configuration registers only take writes in standby.
    int32_t const odr = FakeRegs_LastWrite (REG_ODR_CONFIG);
    TEST_ASSERT_EQUAL_INT32 ((int32_t)g_FakeWriteCount - 1, odr);
    TEST_ASSERT_EQUAL_HEX8 (0xBDU, FakeRegs_WriteValue (odr));
}

void test_Init_RejectedOsr_Fails (void) {
    // The part drops an OSR its ODR cannot fit to 2x/2x and says so only here.
    g_FakeRegs[REG_OSR_EFF][0] = 0x09U;
    TEST_ASSERT_NOT_EQUAL (eSTATUS_SUCCESS, Bmp581_Init (&s_Desc, &s_Drv));
}

void test_Init_NoResetReport_Fails (void) {
    g_FakeRegs[REG_INT_STATUS][0] = 0x00U;
    TEST_ASSERT_NOT_EQUAL (eSTATUS_SUCCESS, Bmp581_Init (&s_Desc, &s_Drv));
}

void test_Init_NvmError_Fails (void) {
    g_FakeRegs[REG_STATUS][0] = 0x06U; // NVM_RDY with NVM_ERR
    TEST_ASSERT_NOT_EQUAL (eSTATUS_SUCCESS, Bmp581_Init (&s_Desc, &s_Drv));
}

void test_Read_DecodesTemperatureAndPressure (void) {
    Init ();
    g_FakeRegs[REG_INT_STATUS][0] = INT_DRDY;
    // 25.5 C x 2^16 = 0x198000; 101325 Pa x 2^6 = 0x62F340.
    uint8_t const raw[] = { 0x00, 0x80, 0x19, 0x40, 0xF3, 0x62 };
    memcpy (g_FakeRegs[REG_TEMP_XLSB], raw, sizeof (raw));

    BaroData_t out = { 0 };
    TEST_ASSERT_EQUAL (eSTATUS_SUCCESS, s_Drv.Read (s_Drv.ctx, false, &out));
    TEST_ASSERT_FLOAT_WITHIN (1e-4F, 25.5F, out.temperatureC);
    TEST_ASSERT_FLOAT_WITHIN (0.02F, 101325.0F, out.pressurePa);
}

void test_Read_SignExtendsANegativeTemperature (void) {
    Init ();
    g_FakeRegs[REG_INT_STATUS][0] = INT_DRDY;
    // -10.25 C x 2^16 = -671744, 0xF5C000 in 24-bit two's complement.
    uint8_t const raw[] = { 0x00, 0xC0, 0xF5, 0x40, 0xF3, 0x62 };
    memcpy (g_FakeRegs[REG_TEMP_XLSB], raw, sizeof (raw));

    BaroData_t out = { 0 };
    TEST_ASSERT_EQUAL (eSTATUS_SUCCESS, s_Drv.Read (s_Drv.ctx, false, &out));
    TEST_ASSERT_FLOAT_WITHIN (1e-4F, -10.25F, out.temperatureC);
}

void test_Read_NoNewSample_IsBusy (void) {
    Init ();
    g_FakeRegs[REG_INT_STATUS][0] = 0x00U;

    BaroData_t out = { 0 };
    TEST_ASSERT_EQUAL (eSTATUS_BUSY, s_Drv.Read (s_Drv.ctx, false, &out));
}

int main (void) {
    UNITY_BEGIN ();
    RUN_TEST (test_Init_ConfiguresAndStartsNormalModeLast);
    RUN_TEST (test_Init_RejectedOsr_Fails);
    RUN_TEST (test_Init_NoResetReport_Fails);
    RUN_TEST (test_Init_NvmError_Fails);
    RUN_TEST (test_Read_DecodesTemperatureAndPressure);
    RUN_TEST (test_Read_SignExtendsANegativeTemperature);
    RUN_TEST (test_Read_NoNewSample_IsBusy);
    return UNITY_END ();
}
