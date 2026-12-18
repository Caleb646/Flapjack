/*
 * common/ring_buff as the UART transmit rings use it: the writer checks
 * RingBuffGetFree and writes all or nothing, and the reader takes up to 16
 * bytes a refill with RingBuffRead, or one at a time in UartPort_FlushPolled.
 * Write and Read now publish their index once, so these pin the wrap, where
 * they used to store it twice.
 */

#include "unity/unity.h"

#include "common/ring_buff.h"

#include <stdint.h>
#include <string.h>

static uint8_t s_Storage[64];
static RingBuff s_Ring;

void setUp (void) {
    TEST_ASSERT_EQUAL_UINT8 (1U, RingBuffInit (s_Storage, sizeof (s_Storage), &s_Ring));
}

void tearDown (void) {
}

static void Fill (uint8_t* p, uint32_t len, uint8_t first) {
    for (uint32_t i = 0; i < len; ++i) {
        p[i] = (uint8_t)(first + i);
    }
}

static void test_Free_IsSizeMinusOne (void) {
    uint8_t data[sizeof (s_Storage)];
    Fill (data, sizeof (data), 0);
    TEST_ASSERT_EQUAL_size_t (sizeof (s_Storage) - 1U, RingBuffGetFree (&s_Ring));
    TEST_ASSERT_EQUAL_size_t (sizeof (s_Storage) - 1U, RingBuffWrite (&s_Ring, data, sizeof (data)));
    TEST_ASSERT_EQUAL_size_t (0U, RingBuffGetFree (&s_Ring));
}

/* Writes and reads of odd sizes walk the indexes round the end of the buffer
 * many times. Everything comes out once, in order, and the free count is right
 * after every step. */
static void test_Wrap_KeepsOrderAndCount (void) {
    uint8_t data[500];
    uint8_t out[500];
    Fill (data, sizeof (data), 0);
    uint32_t sent = 0U;
    uint32_t got  = 0U;
    while (got < sizeof (data)) {
        uint32_t len = (sizeof (data) - sent) < 23U ? (sizeof (data) - sent) : 23U;
        if (len > 0U && RingBuffGetFree (&s_Ring) >= len) {
            TEST_ASSERT_EQUAL_size_t (len, RingBuffWrite (&s_Ring, &data[sent], len));
            sent += len;
        }
        got += (uint32_t)RingBuffRead (&s_Ring, &out[got], 16U);
        TEST_ASSERT_EQUAL_size_t (sent - got, RingBuffGetFull (&s_Ring));
        TEST_ASSERT_EQUAL_size_t (sizeof (s_Storage) - 1U - (sent - got), RingBuffGetFree (&s_Ring));
    }
    TEST_ASSERT_EQUAL_UINT8_ARRAY (data, out, sizeof (data));
}

/* A write that ends exactly at the buffer's end leaves the index at 0, not at
 * size, so the next read and write both start at the front. */
static void test_WriteEndingAtTheEnd_WrapsToZero (void) {
    uint8_t data[sizeof (s_Storage)];
    uint8_t out[sizeof (s_Storage)];
    Fill (data, sizeof (data), 0);
    TEST_ASSERT_EQUAL_size_t (40U, RingBuffWrite (&s_Ring, data, 40U));
    TEST_ASSERT_EQUAL_size_t (40U, RingBuffRead (&s_Ring, out, 40U));
    TEST_ASSERT_EQUAL_size_t (24U, RingBuffWrite (&s_Ring, data, 24U));
    TEST_ASSERT_EQUAL_UINT32 (0U, s_Ring.w);
    TEST_ASSERT_EQUAL_size_t (24U, RingBuffRead (&s_Ring, out, 24U));
    TEST_ASSERT_EQUAL_UINT32 (0U, s_Ring.r);
    TEST_ASSERT_EQUAL_UINT8_ARRAY (data, out, 24U);
}

/* What a port with no ring for one kind of write sees: every write refused. */
static void test_ZeroedRing_HasNoRoom (void) {
    RingBuff none;
    memset (&none, 0, sizeof (none));
    TEST_ASSERT_EQUAL_UINT8 (0U, RingBuffInit (NULL, 16U, &none));
    TEST_ASSERT_EQUAL_size_t (0U, RingBuffGetFree (&none));
    uint8_t byte;
    TEST_ASSERT_EQUAL_size_t (0U, RingBuffRead (&none, &byte, 1U));
}

int main (void) {
    UNITY_BEGIN ();
    RUN_TEST (test_Free_IsSizeMinusOne);
    RUN_TEST (test_Wrap_KeepsOrderAndCount);
    RUN_TEST (test_WriteEndingAtTheEnd_WrapsToZero);
    RUN_TEST (test_ZeroedRing_HasNoRoom);
    return UNITY_END ();
}
