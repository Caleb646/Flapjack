/*
 * The tfp_format printf subset behind every LOG_* call, and the Log record
 * each call sends.
 *
 * tfp_format is tested through tfp_sprintf so the output can be compared
 * directly. The long-modifier cases matter on the target: arm-none-eabi makes
 * uint32_t an unsigned long, so PRIu32 expands to "lu". Without 'l' support
 * "%lu" printed a literal 'u' and left its argument on the va_list, shifting
 * every later argument into the wrong slot.
 *
 * The records are caught by a logger sink and decoded with nanopb, as the host
 * tools decode them. The LOG_DATA macros are checked the same way, since their
 * whole text is a format string assembled by the preprocessor.
 */

#include "unity/unity.h"

#include "common/maths.h"
#include "core/log/format.h"
#include "core/log/logger.h"

#include "flapjack.pb.h"
#include "pb_decode.h"

#include <limits.h>
#include <stdint.h>
#include <string.h>

static char gBuf[256];
static Log gRecord;
static uint32_t gRecords;

static void CaptureRecord (uint8_t const* pData, uint32_t len) {
    pb_istream_t is = pb_istream_from_buffer (pData, len);
    gRecord         = (Log)Log_init_zero;
    TEST_ASSERT_TRUE (pb_decode (&is, Log_fields, &gRecord));
    gRecords++;
}

void setUp (void) {
    gRecords = 0U;
    TEST_ASSERT_EQUAL (eSTATUS_SUCCESS, LoggerAddSink (CaptureRecord));
}

void tearDown (void) {
    (void)LoggerRemoveSink (CaptureRecord);
}

static void test_Format_LongUnsigned (void) {
    tfp_sprintf (gBuf, "%lu", 4000000000UL);
    TEST_ASSERT_EQUAL_STRING ("4000000000", gBuf);
}

static void test_Format_LongSigned (void) {
    tfp_sprintf (gBuf, "%ld|%ld|%ld", -123456789L, 0L, 2147483647L);
    TEST_ASSERT_EQUAL_STRING ("-123456789|0|2147483647", gBuf);
}

static void test_Format_LongHex (void) {
    tfp_sprintf (gBuf, "%lx|%08lX", 0xdeadbeefUL, 0xABCUL);
    TEST_ASSERT_EQUAL_STRING ("deadbeef|00000ABC", gBuf);
}

static void test_Format_LongDoesNotShiftLaterArguments (void) {
    tfp_sprintf (gBuf, "%lu %s %d", 7UL, "ok", -3);
    TEST_ASSERT_EQUAL_STRING ("7 ok -3", gBuf);
}

static void test_Format_LongMaxFitsTheDigitBuffer (void) {
    tfp_sprintf (gBuf, "%lu", ULONG_MAX);
    TEST_ASSERT_EQUAL_STRING ((sizeof (long) == 8) ? "18446744073709551615" : "4294967295", gBuf);
}

static void test_Format_PlainSpecifiersUnchanged (void) {
    tfp_sprintf (gBuf, "%d %u %x %X %c %s %5d %03u %%", -42, 42U, 0xabU, 0xabU, 'z', "str", 7, 9U);
    TEST_ASSERT_EQUAL_STRING ("-42 42 ab AB z str     7 009 %", gBuf);
}

/* 266 is 0x10A: a byte of the encoded line number is '\n', which once flushed a line early. */
static void test_Log_RecordCarriesEveryField (void) {
    Logger_Log (LOGGER_LEVEL_WARN, "Some_Function", 266U, "x=%d %s", -7, "ok");
    TEST_ASSERT_EQUAL_UINT32 (1U, gRecords);
    TEST_ASSERT_EQUAL (LogLevel_LEVEL_WARN, gRecord.level);
    TEST_ASSERT_EQUAL_UINT32 (7U, gRecord.core);
    TEST_ASSERT_EQUAL_STRING ("Some_Function", gRecord.function);
    TEST_ASSERT_EQUAL_UINT32 (266U, gRecord.line);
    TEST_ASSERT_EQUAL_STRING ("x=-7 ok", gRecord.text);
}

static void test_Log_LongTextIsCutAndMarked (void) {
    char longText[300];
    memset (longText, 'a', sizeof (longText) - 1U);
    longText[sizeof (longText) - 1U] = '\0';
    Logger_Log (LOGGER_LEVEL_INFO, "f", 1U, "%s", longText);
    TEST_ASSERT_EQUAL_size_t (sizeof (gRecord.text) - 1U, strlen (gRecord.text));
    TEST_ASSERT_EQUAL_CHAR ('~', gRecord.text[sizeof (gRecord.text) - 2U]);
    TEST_ASSERT_EQUAL_CHAR ('a', gRecord.text[0]);
}

static void test_Log_LongFunctionNameIsCut (void) {
    Logger_Log (LOGGER_LEVEL_INFO, "A_Function_Name_Well_Past_Forty_Characters_Long", 1U, "t");
    TEST_ASSERT_EQUAL_size_t (sizeof (gRecord.function) - 1U, strlen (gRecord.function));
    TEST_ASSERT_EQUAL_STRING ("t", gRecord.text);
}

static void test_LogData_FourFloatsPrintsValuesInMilliUnits (void) {
    LOG_4_FLOATS ("t", a, 1.5F, b, -0.25F, c, 0.0F, d, 2.0F);
    TEST_ASSERT_EQUAL (LogLevel_LEVEL_DATA, gRecord.level);
    TEST_ASSERT_EQUAL_STRING ("t", gRecord.function);
    TEST_ASSERT_EQUAL_STRING ("{\"a\":1500,\"b\":-250,\"c\":0,\"d\":2000}", gRecord.text);
}

static void test_LogData_ImuGyroAboveInt16RangeDoesNotWrap (void) {
    Vec3f const accel = { .x = 0.0F, .y = 0.0F, .z = 9.81F };
    Vec3f const gyro  = { .x = 500.0F, .y = -1999.5F, .z = 32.768F };
    LOG_DATA_IMU_DATA (accel, gyro);
    TEST_ASSERT_EQUAL_STRING ("{\"ax\":0,\"ay\":0,\"az\":9810,\"gx\":500000,\"gy\":-1999500,\"gz\":32768}", gRecord.text);
}

int main (void) {
    UNITY_BEGIN ();
    RUN_TEST (test_Format_LongUnsigned);
    RUN_TEST (test_Format_LongSigned);
    RUN_TEST (test_Format_LongHex);
    RUN_TEST (test_Format_LongDoesNotShiftLaterArguments);
    RUN_TEST (test_Format_LongMaxFitsTheDigitBuffer);
    RUN_TEST (test_Format_PlainSpecifiersUnchanged);
    RUN_TEST (test_Log_RecordCarriesEveryField);
    RUN_TEST (test_Log_LongTextIsCutAndMarked);
    RUN_TEST (test_Log_LongFunctionNameIsCut);
    RUN_TEST (test_LogData_FourFloatsPrintsValuesInMilliUnits);
    RUN_TEST (test_LogData_ImuGyroAboveInt16RangeDoesNotWrap);
    return UNITY_END ();
}
