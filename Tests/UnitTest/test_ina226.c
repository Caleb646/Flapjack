/*
 * INA226 battery monitor driver (drivers/power/ina226.c) against register
 * contents on a fake I2C bus (stubs/fake_regs.c).
 *
 * Registers are 16-bit and big-endian on the wire (datasheet SBOS547, section
 * 7.5.4), which a byte-order slip in either direction would break here: the
 * fake records writes as bytes and the tests read them back big-endian.
 */

#include "drivers/power/ina226.h"

#include "fake_regs.h"
#include "unity/unity.h"

#include <string.h>

#ifndef UNIT_TEST
#error "UNIT_TEST should be defined in this file"
#endif

#define REG_CONFIG      0x00U
#define REG_BUS_VOLTAGE 0x02U
#define REG_CURRENT     0x04U
#define REG_CALIBRATION 0x05U
#define REG_MASK_ENABLE 0x06U
#define REG_ALERT_LIMIT 0x07U
#define REG_MANUF_ID    0xFEU
#define REG_DIE_ID      0xFFU

#define MASK_CVRF       0x0008U

static SerialDeviceDesc_t s_Desc;

static void SetReg (uint8_t reg, uint16_t value) {
    g_FakeRegs[reg][0] = (uint8_t)(value >> 8U);
    g_FakeRegs[reg][1] = (uint8_t)value;
}

void setUp (void) {
    FakeRegs_Reset ();
    SetReg (REG_MANUF_ID, 0x5449U); // "TI"
    SetReg (REG_DIE_ID, 0x2260U);
}

void tearDown (void) {
}

void test_Init_ResetsThenConfigures (void) {
    TEST_ASSERT_EQUAL (eSTATUS_SUCCESS, Ina226_Init (&s_Desc));

    // A reset first, since the MCU can restart without the part.
    TEST_ASSERT_EQUAL_UINT8 (REG_CONFIG, g_FakeWrites[0].reg);
    TEST_ASSERT_EQUAL_HEX16 (0x8000U, FakeRegs_WriteValue (0));
    TEST_ASSERT_EQUAL_HEX16 (0x4327U, FakeRegs_WriteValue (FakeRegs_LastWrite (REG_CONFIG)));
    // CAL = 0.00512 / (5 mA/LSB x 0.5 mOhm) = 2048.
    TEST_ASSERT_EQUAL_HEX16 (2048U, FakeRegs_WriteValue (FakeRegs_LastWrite (REG_CALIBRATION)));
    // 5.5 V / 1.25 mV = 4400: the "battery present" threshold, as bus LSBs.
    TEST_ASSERT_EQUAL_UINT16 (4400U, FakeRegs_WriteValue (FakeRegs_LastWrite (REG_ALERT_LIMIT)));
    TEST_ASSERT_EQUAL_HEX16 (0x1000U, FakeRegs_WriteValue (FakeRegs_LastWrite (REG_MASK_ENABLE))); // BUL
}

void test_Init_AnyDieRevision_IsAccepted (void) {
    SetReg (REG_DIE_ID, 0x2261U);
    TEST_ASSERT_EQUAL (eSTATUS_SUCCESS, Ina226_Init (&s_Desc));
}

void test_Init_OtherPart_IsRefused (void) {
    SetReg (REG_DIE_ID, 0x2270U);
    TEST_ASSERT_EQUAL (eSTATUS_DEV_ERROR, Ina226_Init (&s_Desc));
    SetReg (REG_DIE_ID, 0x2260U);
    SetReg (REG_MANUF_ID, 0x0000U);
    TEST_ASSERT_EQUAL (eSTATUS_DEV_ERROR, Ina226_Init (&s_Desc));
}

void test_Read_DecodesBusAndCurrent (void) {
    TEST_ASSERT_EQUAL (eSTATUS_SUCCESS, Ina226_Init (&s_Desc));
    SetReg (REG_MASK_ENABLE, MASK_CVRF);
    SetReg (REG_BUS_VOLTAGE, 10080U); // x 1.25 mV = 12.6 V
    SetReg (REG_CURRENT, 200U);       // x 5 mA = 1.0 A

    Ina226Data_t out = { 0 };
    TEST_ASSERT_EQUAL (eSTATUS_SUCCESS, Ina226_Read (&out));
    TEST_ASSERT_FLOAT_WITHIN (1e-4F, 12.6F, out.busVolts);
    TEST_ASSERT_FLOAT_WITHIN (1e-4F, 1.0F, out.currentAmps);

    SetReg (REG_CURRENT, 0xFF38U); // -200: current is signed
    TEST_ASSERT_EQUAL (eSTATUS_SUCCESS, Ina226_Read (&out));
    TEST_ASSERT_FLOAT_WITHIN (1e-4F, -1.0F, out.currentAmps);
}

void test_Read_NoNewConversion_IsBusy (void) {
    TEST_ASSERT_EQUAL (eSTATUS_SUCCESS, Ina226_Init (&s_Desc));
    SetReg (REG_MASK_ENABLE, 0x1000U); // BUL set, CVRF clear

    Ina226Data_t out = { 0 };
    TEST_ASSERT_EQUAL (eSTATUS_BUSY, Ina226_Read (&out));
}

int main (void) {
    UNITY_BEGIN ();
    RUN_TEST (test_Init_ResetsThenConfigures);
    RUN_TEST (test_Init_AnyDieRevision_IsAccepted);
    RUN_TEST (test_Init_OtherPart_IsRefused);
    RUN_TEST (test_Read_DecodesBusAndCurrent);
    RUN_TEST (test_Read_NoNewConversion_IsBusy);
    return UNITY_END ();
}
