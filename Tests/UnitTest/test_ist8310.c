/*
 * IST8310 magnetometer driver (drivers/mag/ist8310.c) against register
 * contents on a fake I2C bus (stubs/fake_regs.c).
 *
 * The data registers below are encoded the way the SIL's IST8310 model
 * (Scripts/renode/IST8310.cs) and the datasheet both lay them out: int16 per
 * axis, low byte first, 0.3 uT/LSB, in the part's left-handed frame. The SIL
 * proves the model and the driver agree with each other; this pins the driver
 * to the datasheet, so the two cannot drift together.
 */

#include "drivers/mag/magdrv.h"

#include "fake_regs.h"
#include "unity/unity.h"

#include <string.h>

#ifndef UNIT_TEST
#error "UNIT_TEST should be defined in this file"
#endif

#define REG_WAI      0x00U
#define REG_STAT1    0x02U
#define REG_DATA_X_L 0x03U
#define REG_CNTL1    0x0AU
#define REG_CNTL2    0x0BU
#define REG_AVGCNTL  0x41U
#define REG_PDCNTL   0x42U

static SerialDeviceDesc_t s_Desc;
static MagDriver_t s_Drv;

void setUp (void) {
    FakeRegs_Reset ();
    memset (&s_Drv, 0, sizeof (s_Drv));
    g_FakeRegs[REG_WAI][0] = 0x10U;
}

void tearDown (void) {
}

static void Init (void) {
    TEST_ASSERT_EQUAL (eSTATUS_SUCCESS, Ist8310_Init (&s_Desc, &s_Drv));
}

void test_Init_ConfiguresThenTriggers (void) {
    Init ();

    TEST_ASSERT_EQUAL_HEX8 (0x01U, FakeRegs_WriteValue (FakeRegs_LastWrite (REG_CNTL2))); // SRST
    // 16x averaging on Y (bits 5:3) and on X and Z (bits 2:0): code 0b100 in each.
    TEST_ASSERT_EQUAL_HEX8 (0x24U, FakeRegs_WriteValue (FakeRegs_LastWrite (REG_AVGCNTL)));
    TEST_ASSERT_EQUAL_HEX8 (0xC0U, FakeRegs_WriteValue (FakeRegs_LastWrite (REG_PDCNTL)));

    // The reset first, and the single-measurement trigger last, after the configuration.
    TEST_ASSERT_EQUAL_UINT8 (REG_CNTL2, g_FakeWrites[0].reg);
    TEST_ASSERT_EQUAL_INT32 ((int32_t)g_FakeWriteCount - 1, FakeRegs_LastWrite (REG_CNTL1));
    TEST_ASSERT_EQUAL_HEX8 (0x01U, FakeRegs_WriteValue (FakeRegs_LastWrite (REG_CNTL1)));
}

void test_Init_WrongChipId_Fails (void) {
    g_FakeRegs[REG_WAI][0] = 0x50U;
    TEST_ASSERT_NOT_EQUAL (eSTATUS_SUCCESS, Ist8310_Init (&s_Desc, &s_Drv));
}

void test_Read_DecodesFieldAndUndoesTheLeftHandedY (void) {
    Init ();
    g_FakeRegs[REG_STAT1][0] = 0x01U; // DRDY
    // X +1000, Y -500, Z -32768 counts.
    uint8_t const raw[] = { 0xE8, 0x03, 0x0C, 0xFE, 0x00, 0x80 };
    memcpy (g_FakeRegs[REG_DATA_X_L], raw, sizeof (raw));
    uint32_t const writesBefore = g_FakeWriteCount;

    MagData_t out = { 0 };
    TEST_ASSERT_EQUAL (eSTATUS_SUCCESS, s_Drv.Read (s_Drv.ctx, false, &out));
    TEST_ASSERT_FLOAT_WITHIN (1e-3F, 300.0F, out.field.x);
    TEST_ASSERT_FLOAT_WITHIN (1e-3F, 150.0F, out.field.y); // negated: see ist8310.c
    TEST_ASSERT_FLOAT_WITHIN (1e-2F, -9830.4F, out.field.z);

    // No continuous mode: every read starts the next measurement.
    TEST_ASSERT_EQUAL_UINT32 (writesBefore + 1U, g_FakeWriteCount);
    TEST_ASSERT_EQUAL_UINT8 (REG_CNTL1, g_FakeWrites[writesBefore].reg);
}

void test_Read_NotReady_IsBusyAndRetriggersAfterThreeMisses (void) {
    Init ();
    uint32_t const writesBefore = g_FakeWriteCount;
    MagData_t out = { 0 };

    TEST_ASSERT_EQUAL (eSTATUS_BUSY, s_Drv.Read (s_Drv.ctx, false, &out));
    TEST_ASSERT_EQUAL (eSTATUS_BUSY, s_Drv.Read (s_Drv.ctx, false, &out));
    TEST_ASSERT_EQUAL_UINT32 (writesBefore, g_FakeWriteCount);

    // A lost measurement would otherwise leave the part in stand-by for good.
    TEST_ASSERT_EQUAL (eSTATUS_BUSY, s_Drv.Read (s_Drv.ctx, false, &out));
    TEST_ASSERT_EQUAL_UINT32 (writesBefore + 1U, g_FakeWriteCount);
    TEST_ASSERT_EQUAL_UINT8 (REG_CNTL1, g_FakeWrites[writesBefore].reg);
}

int main (void) {
    UNITY_BEGIN ();
    RUN_TEST (test_Init_ConfiguresThenTriggers);
    RUN_TEST (test_Init_WrongChipId_Fails);
    RUN_TEST (test_Read_DecodesFieldAndUndoesTheLeftHandedY);
    RUN_TEST (test_Read_NotReady_IsBusyAndRetriggersAfterThreeMisses);
    return UNITY_END ();
}
