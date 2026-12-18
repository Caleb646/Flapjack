/*
 * GPS receiver tests: the UBX frame assembler and the NAV-PVT decode in
 * drivers/gps/gps.c.
 *
 * The golden frames below are produced by Scripts/sim/ubx.py - the same encoder
 * the SIL bridge puts on the GPS UART - so the host encoder and the firmware
 * parser cannot drift apart. Same arrangement as test_crsf.c.
 *
 * The regressions this file mainly guards: a fix must populate every field it
 * carries (test_NavPvt_PopulatesOutData), and a receiver with no lock must not
 * read as a fix at 0,0 (test_NoFixFrame_IsNotReportedAsAFix).
 *
 * Doubles are compared with fabs rather than TEST_ASSERT_DOUBLE_WITHIN because
 * Unity excludes double support by default (unity_internals.h).
 */

#include "drivers/gps/gpsdrv.h"

#include "unity/unity.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#ifndef UNIT_TEST
#error "UNIT_TEST should be defined in this file"
#endif

/* gps.c reaches the UART only through Ublox_Init. Nothing here drives a real
 * port - the assembler is fed directly, exactly as the RX ISR feeds it, and the
 * backend's Read/IsDataReady are called through the same signatures the vtable
 * binds - so this satisfies the linker instead of pulling in uart.c, which does
 * not build against stubs/hal_stub.c.
 *
 * Those backend functions are file-static in the firmware and reachable here
 * only because they are declared STATIC, which core_shared.h expands to nothing
 * under UNIT_TEST. */
eSTATUS_t UartPort_Init (UartPort_t* pOutPort) {
    (void)pOutPort;
    return eSTATUS_SUCCESS;
}

/* Every write, with the baud the port was at when it went out. Gps_SetBaud
 * re-inits the port with a new cfg.baudRate, so that is what the receiver at
 * the other end would have heard it at. */
#define MAX_WRITES 16U
static uint8_t s_TxBytes[256];
static uint32_t s_TxLen = 0;
static uint32_t s_TxWrites = 0;
static uint32_t s_TxOffset[MAX_WRITES];
static uint32_t s_TxBaud[MAX_WRITES];

eSTATUS_t UartPort_Write (UartPort_t* pPort, uint8_t const* pData, uint32_t size) {
    TEST_ASSERT_LESS_OR_EQUAL_UINT32 (sizeof (s_TxBytes), s_TxLen + size);
    TEST_ASSERT_LESS_THAN_UINT32 (MAX_WRITES, s_TxWrites);
    s_TxOffset[s_TxWrites] = s_TxLen;
    s_TxBaud[s_TxWrites]   = pPort->cfg.baudRate;
    s_TxWrites++;
    memcpy (&s_TxBytes[s_TxLen], pData, size);
    s_TxLen += size;
    return eSTATUS_SUCCESS;
}

void Gps_DataReceivedHandler (void* ctx, uint8_t const* pData, uint32_t size);
eSTATUS_t Gps_Read (void* ctx, bool forcePolling, GpsData_t* pOutData);
bool Gps_IsDataReady (void* ctx);

/* The data-ready signal the RX handler raises. Ublox_Init copies cfg.signal
 * into it on the board; here it is written directly, for the same reason the
 * assembler is fed directly rather than through a UART. */
extern DataReadySignal_t s_Signal;
extern UartPort_t* s_pGpsPort;
extern bool s_HasSentConfig;
extern uint32_t s_UbxIndex;
extern bool volatile s_SawNmea;
extern uint32_t s_usLastUbx;

static UartPort_t s_TestPort;

/* --- golden frames, from `python -m sim.ubx` ------------------------------- */

/* 37.6189 N, 122.3750 W, 100.0 m MSL, velocity N 3.0 E -4.0 D 0.5 m/s, 9
 * satellites, hAcc 1.5 m, vAcc 2.5 m, 3D with gnssFixOK. */
static uint8_t const GOLDEN_PVT[] = {
    0xB5, 0x62, 0x01, 0x07, 0x5C, 0x00, 0x40, 0xE2, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x03, 0x01, 0x00, 0x09,
    0x90, 0x0E, 0x0F, 0xB7, 0x48, 0x30, 0x6C, 0x16, 0xA0, 0x86, 0x01, 0x00, 0xA0, 0x86, 0x01,
    0x00, 0xDC, 0x05, 0x00, 0x00, 0xC4, 0x09, 0x00, 0x00, 0xB8, 0x0B, 0x00, 0x00, 0x60, 0xF0,
    0xFF, 0xFF, 0xF4, 0x01, 0x00, 0x00, 0x88, 0x13, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xC8,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x57, 0x62,
};

/* No fix: fixType 0, gnssFixOK clear, 3 satellites. */
static uint8_t const GOLDEN_PVT_NO_FIX[] = {
    0xB5, 0x62, 0x01, 0x07, 0x5C, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x03,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0xB8, 0x82, 0x01, 0x00, 0xB8, 0x82, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x28,
    0x23, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x28, 0x79,
};

#define EXPECT_LAT (37.6189)
#define EXPECT_LON (-122.3750)
/* NAV-PVT carries 1e-7 degree integers, so the decode is exact to a double. A
 * float narrowing anywhere would show as ~1e-6 and fail here. */
#define COORD_EPS 1e-9

void setUp (void) {
    s_pGpsPort = &s_TestPort;
    s_UbxIndex = 0;
    s_SawNmea    = false;
    /* Host time stands still at 0, so a frame "just now" keeps the silence
     * check quiet; a test makes the receiver silent by moving this back. */
    s_usLastUbx  = 0;
    GpsData_t scratch;
    (void)Gps_Read (NULL, false, &scratch);
    /* No signal by default: that is the polling configuration, which every
     * other test in this file exercises. */
    memset (&s_Signal, 0, sizeof (s_Signal));
    s_HasSentConfig = false;
    s_TxLen         = 0;
    s_TxWrites      = 0;
    s_TestPort.cfg.baudRate = 38400U;
}

void tearDown (void) {
}

static void Feed (uint8_t const* pData, uint32_t len) {
    Gps_DataReceivedHandler (NULL, pData, len);
}

static void FeedText (char const* pText) {
    Gps_DataReceivedHandler (NULL, (uint8_t const*)pText, (uint32_t)strlen (pText));
}

static void AssertClose (double expected, double actual, double eps, char const* pWhat) {
    TEST_ASSERT_TRUE_MESSAGE (fabs (expected - actual) < eps, pWhat);
}

/* Any UBX frame, checksummed, into pOut. Returns its length. */
static uint32_t MakeFrame (uint8_t cls, uint8_t id, uint8_t const* pPayload, uint16_t len, uint8_t* pOut) {
    pOut[0] = 0xB5;
    pOut[1] = 0x62;
    pOut[2] = cls;
    pOut[3] = id;
    pOut[4] = (uint8_t)(len & 0xFFU);
    pOut[5] = (uint8_t)(len >> 8);
    if (len) {
        memcpy (&pOut[6], pPayload, len);
    }
    uint8_t a = 0;
    uint8_t b = 0;
    for (uint32_t i = 2; i < 6U + len; ++i) {
        a = (uint8_t)(a + pOut[i]);
        b = (uint8_t)(b + a);
    }
    pOut[6U + len] = a;
    pOut[7U + len] = b;
    return 8U + len;
}

/* --- the assembler --------------------------------------------------------- */

static void test_NoFrame_UpdateFails (void) {
    GpsData_t out = { 0 };
    TEST_ASSERT_FALSE (Gps_IsDataReady (NULL));
    TEST_ASSERT_NOT_EQUAL (eSTATUS_SUCCESS, Gps_Read (NULL, false, &out));
}

static void test_PartialFrame_IsNotReadyUntilLastByte (void) {
    Feed (GOLDEN_PVT, sizeof (GOLDEN_PVT) - 1U);
    TEST_ASSERT_FALSE_MESSAGE (Gps_IsDataReady (NULL), "frame must not be ready before its checksum");
    Feed (&GOLDEN_PVT[sizeof (GOLDEN_PVT) - 1U], 1U);
    TEST_ASSERT_TRUE (Gps_IsDataReady (NULL));
}

static void test_LeadingGarbage_IsResynced (void) {
    /* A lone sync byte and a sync byte followed by the wrong second byte are
     * both noise the assembler must walk past. */
    static uint8_t const garbage[] = { 0x00, 0xB5, 0x00, 0x62, 0xB5, 0xB5 };
    GpsData_t out = { 0 };
    Feed (garbage, sizeof (garbage));
    Feed (&GOLDEN_PVT[1], sizeof (GOLDEN_PVT) - 1U);   // the 0xB5 above starts it
    TEST_ASSERT_EQUAL (eSTATUS_SUCCESS, Gps_Read (NULL, false, &out));
    AssertClose (EXPECT_LAT, out.latitude, COORD_EPS, "latitude after resync");
}

static void test_ByteAtATime_MatchesBulkDelivery (void) {
    GpsData_t bulk = { 0 };
    GpsData_t bytes = { 0 };
    Feed (GOLDEN_PVT, sizeof (GOLDEN_PVT));
    TEST_ASSERT_EQUAL (eSTATUS_SUCCESS, Gps_Read (NULL, false, &bulk));
    for (uint32_t i = 0; i < sizeof (GOLDEN_PVT); ++i) {
        Feed (&GOLDEN_PVT[i], 1U);
    }
    TEST_ASSERT_EQUAL (eSTATUS_SUCCESS, Gps_Read (NULL, false, &bytes));
    AssertClose (bulk.latitude, bytes.latitude, COORD_EPS, "latitude");
    AssertClose (bulk.longitude, bytes.longitude, COORD_EPS, "longitude");
    TEST_ASSERT_EQUAL_FLOAT (bulk.velNed[1], bytes.velNed[1]);
}

static void test_NavPvt_PopulatesOutData (void) {
    GpsData_t out = { 0 };
    Feed (GOLDEN_PVT, sizeof (GOLDEN_PVT));
    TEST_ASSERT_EQUAL (eSTATUS_SUCCESS, Gps_Read (NULL, false, &out));
    AssertClose (EXPECT_LAT, out.latitude, COORD_EPS, "latitude");
    AssertClose (EXPECT_LON, out.longitude, COORD_EPS, "longitude");
    TEST_ASSERT_FLOAT_WITHIN (1e-3F, 100.0F, out.altitude);
    TEST_ASSERT_FLOAT_WITHIN (1e-3F, 3.0F, out.velNed[0]);
    TEST_ASSERT_FLOAT_WITHIN (1e-3F, -4.0F, out.velNed[1]);
    TEST_ASSERT_FLOAT_WITHIN (1e-3F, 0.5F, out.velNed[2]);
    TEST_ASSERT_FLOAT_WITHIN (1e-3F, 1.5F, out.hAcc);
    TEST_ASSERT_FLOAT_WITHIN (1e-3F, 2.5F, out.vAcc);
    TEST_ASSERT_EQUAL_UINT8 (9U, out.satellitesInUse);
    TEST_ASSERT_EQUAL_UINT8 (3U, out.fixType);
}

static void test_NoFixFrame_IsNotReportedAsAFix (void) {
    GpsData_t out = { 0 };
    out.fixType = 3U;
    Feed (GOLDEN_PVT_NO_FIX, sizeof (GOLDEN_PVT_NO_FIX));
    TEST_ASSERT_EQUAL (eSTATUS_UNSUPPORTED, Gps_Read (NULL, false, &out));
    TEST_ASSERT_EQUAL_UINT8 (0U, out.fixType);
    TEST_ASSERT_EQUAL_UINT8 (3U, out.satellitesInUse);
}

static void test_FixWithoutGnssFixOk_IsNotAFix (void) {
    /* fixType 3 alone is not enough: gnssFixOK is the receiver saying the fix
     * passed its own masks. */
    uint8_t frame[sizeof (GOLDEN_PVT)];
    MakeFrame (0x01, 0x07, &GOLDEN_PVT[6], 92U, frame);
    frame[6 + 21] = 0x00;
    MakeFrame (0x01, 0x07, &frame[6], 92U, frame);
    GpsData_t out = { 0 };
    Feed (frame, sizeof (frame));
    TEST_ASSERT_EQUAL (eSTATUS_UNSUPPORTED, Gps_Read (NULL, false, &out));
    TEST_ASSERT_EQUAL_UINT8 (0U, out.fixType);
}

static void test_NextFrameArriving_DoesNotCorruptLatest (void) {
    GpsData_t out = { 0 };
    Feed (GOLDEN_PVT, sizeof (GOLDEN_PVT));
    Feed (GOLDEN_PVT_NO_FIX, 40U);   // the next frame, part-way in
    TEST_ASSERT_EQUAL (eSTATUS_SUCCESS, Gps_Read (NULL, false, &out));
    AssertClose (EXPECT_LAT, out.latitude, COORD_EPS, "latitude");
}

static void test_BadChecksum_IsRejected (void) {
    uint8_t frame[sizeof (GOLDEN_PVT)];
    memcpy (frame, GOLDEN_PVT, sizeof (frame));
    frame[sizeof (frame) - 1U] ^= 0xFFU;
    GpsData_t out = { 0 };
    Feed (frame, sizeof (frame));
    TEST_ASSERT_NOT_EQUAL (eSTATUS_SUCCESS, Gps_Read (NULL, false, &out));
}

static void test_OtherMessage_DoesNotPublish (void) {
    /* ACK-ACK for CFG-PRT: what the receiver answers the config with. */
    static uint8_t const ack[] = { 0x06, 0x00 };
    uint8_t frame[16];
    uint32_t len  = MakeFrame (0x05, 0x01, ack, sizeof (ack), frame);
    GpsData_t out = { 0 };
    Feed (frame, len);
    TEST_ASSERT_EQUAL (eSTATUS_UNSUPPORTED, Gps_Read (NULL, false, &out));
}

static void test_OversizeFrame_IsDroppedAndResynced (void) {
    /* A header claiming 600 bytes, longer than anything the driver reads. */
    static uint8_t const header[] = { 0xB5, 0x62, 0x01, 0x35, 0x58, 0x02 };
    GpsData_t out = { 0 };
    Feed (header, sizeof (header));
    Feed (GOLDEN_PVT, sizeof (GOLDEN_PVT));
    TEST_ASSERT_EQUAL (eSTATUS_SUCCESS, Gps_Read (NULL, false, &out));
    AssertClose (EXPECT_LON, out.longitude, COORD_EPS, "longitude after an oversize header");
}

/* --- the data-ready signal -------------------------------------------------- */

static uint32_t s_NotifyCount = 0;
static void* s_NotifyCtx      = NULL;

static void CountingNotify (void* ctx) {
    ++s_NotifyCount;
    s_NotifyCtx = ctx;
}

static void InstallSignal (void) {
    s_NotifyCount   = 0;
    s_NotifyCtx     = NULL;
    s_Signal.Notify = CountingNotify;
    s_Signal.ctx    = &s_NotifyCount;
}

static void test_CompleteFrame_RaisesSignalOnce (void) {
    InstallSignal ();
    Feed (GOLDEN_PVT, sizeof (GOLDEN_PVT));
    TEST_ASSERT_EQUAL_UINT32_MESSAGE (1U, s_NotifyCount, "one frame, one notification");
    TEST_ASSERT_EQUAL_PTR_MESSAGE (&s_NotifyCount, s_NotifyCtx, "ctx must reach Notify unchanged");
}

static void test_ByteAtATime_RaisesOneSignalPerFrame (void) {
    /* uart.c delivers one byte per RXNE interrupt, so this is the real path - a
     * notification per byte would wake the task 100 times for one fix. */
    InstallSignal ();
    for (uint32_t i = 0; i < sizeof (GOLDEN_PVT); ++i) {
        Feed (&GOLDEN_PVT[i], 1U);
    }
    TEST_ASSERT_EQUAL_UINT32 (1U, s_NotifyCount);
}

static void test_Nmea_RaisesNoSignalButIsReady (void) {
    /* NMEA wakes nothing (a signal would restamp the fix time); the task's
     * poll timeout finds it through IsDataReady. */
    InstallSignal ();
    FeedText ("$GPGSV,1,1,01,03,,,07*7C\r\n");
    TEST_ASSERT_EQUAL_UINT32 (0U, s_NotifyCount);
    TEST_ASSERT_TRUE (Gps_IsDataReady (NULL));
}

static void test_NoSignal_StillAssembles (void) {
    GpsData_t out = { 0 };
    Feed (GOLDEN_PVT, sizeof (GOLDEN_PVT));
    TEST_ASSERT_TRUE (Gps_IsDataReady (NULL));
    TEST_ASSERT_EQUAL (eSTATUS_SUCCESS, Gps_Read (NULL, false, &out));
}

/* --- receiver configuration ------------------------------------------------- */

typedef struct {
    uint32_t measRateMs;
    int pvtRate;          // -1 if no CFG-MSG for NAV-PVT was sent
    uint16_t outProto;
    uint32_t baud;
    bool prtLast;
} SentConfig_t;

/* Walks the writes that went out at `baud` as UBX frames, one per write,
 * checking sync and checksum. */
static SentConfig_t ParseSentConfig (uint32_t baud) {
    SentConfig_t cfg = { .pvtRate = -1 };
    for (uint32_t w = 0; w < s_TxWrites; ++w) {
        if (s_TxBaud[w] != baud) {
            continue;
        }
        uint32_t const offset = s_TxOffset[w];
        uint8_t const* pFrame = &s_TxBytes[offset];
        TEST_ASSERT_LESS_OR_EQUAL_UINT32 (s_TxLen, offset + 8U);
        TEST_ASSERT_EQUAL_HEX8 (0xB5, pFrame[0]);
        TEST_ASSERT_EQUAL_HEX8 (0x62, pFrame[1]);
        uint32_t const payloadLen = (uint32_t)pFrame[4] | ((uint32_t)pFrame[5] << 8);
        uint32_t const frameLen   = payloadLen + 8U;
        TEST_ASSERT_LESS_OR_EQUAL_UINT32 (s_TxLen, offset + frameLen);

        uint8_t ckA = 0;
        uint8_t ckB = 0;
        for (uint32_t j = 2; j < frameLen - 2U; ++j) {
            ckA = (uint8_t)(ckA + pFrame[j]);
            ckB = (uint8_t)(ckB + ckA);
        }
        TEST_ASSERT_EQUAL_HEX8 (ckA, pFrame[frameLen - 2U]);
        TEST_ASSERT_EQUAL_HEX8 (ckB, pFrame[frameLen - 1U]);

        TEST_ASSERT_EQUAL_HEX8 (0x06, pFrame[2]);
        uint8_t const* p = &pFrame[6];
        cfg.prtLast      = false;
        if (pFrame[3] == 0x08) {
            TEST_ASSERT_EQUAL_UINT32 (6U, payloadLen);
            cfg.measRateMs = (uint32_t)p[0] | ((uint32_t)p[1] << 8);
        } else if (pFrame[3] == 0x01) {
            TEST_ASSERT_EQUAL_UINT32 (3U, payloadLen);
            if (p[0] == 0x01 && p[1] == 0x07) {
                cfg.pvtRate = p[2];
            }
        } else {
            TEST_ASSERT_EQUAL_HEX8 (0x00, pFrame[3]);
            TEST_ASSERT_EQUAL_UINT32 (20U, payloadLen);
            TEST_ASSERT_EQUAL_HEX8 (0x01, p[0]);   // UART1
            cfg.baud     = (uint32_t)p[8] | ((uint32_t)p[9] << 8) | ((uint32_t)p[10] << 16) |
                           ((uint32_t)p[11] << 24);
            cfg.outProto = (uint16_t)(p[14] | (p[15] << 8));
            cfg.prtLast  = true;
        }
    }
    return cfg;
}

static void AssertFullConfig (uint32_t sentAtBaud) {
    SentConfig_t cfg = ParseSentConfig (sentAtBaud);
    TEST_ASSERT_EQUAL_UINT32 (100U, cfg.measRateMs);
    TEST_ASSERT_EQUAL_INT (1, cfg.pvtRate);
    TEST_ASSERT_EQUAL_UINT32 (38400U, cfg.baud);
    TEST_ASSERT_EQUAL_HEX16_MESSAGE (0x0001U, cfg.outProto, "UBX out only");
    TEST_ASSERT_TRUE_MESSAGE (cfg.prtLast, "CFG-PRT must be sent last");
}

/* The config goes out at the receiver's factory 9600 and again at 38400, and
 * the port is left at 38400 whichever the receiver heard. */
static void AssertConfiguredAtBothBauds (void) {
    AssertFullConfig (9600U);
    AssertFullConfig (38400U);
    TEST_ASSERT_EQUAL_UINT32_MESSAGE (9600U, s_TxBaud[0], "the factory baud goes first");
    TEST_ASSERT_EQUAL_UINT32 (38400U, s_TestPort.cfg.baudRate);
}

static void test_NmeaSentence_SendsConfig (void) {
    GpsData_t out = { 0 };
    FeedText ("$GNGLL,3737.13400,N,12222.50000,W,123519.00,A,A*6A\r\n");
    TEST_ASSERT_TRUE (Gps_IsDataReady (NULL));
    (void)Gps_Read (NULL, false, &out);

    AssertConfiguredAtBothBauds ();
    TEST_ASSERT_FALSE (s_SawNmea);
}

static void test_Silence_SendsConfig (void) {
    /* A receiver at 9600 read at 38400 produces noise, never a '$', so silence
     * is the only sign of it. */
    GpsData_t out = { 0 };
    s_usLastUbx = 0U - 1000000U;
    TEST_ASSERT_TRUE (Gps_IsDataReady (NULL));
    (void)Gps_Read (NULL, false, &out);

    AssertConfiguredAtBothBauds ();
}

static void test_BriefSilence_SendsNothing (void) {
    GpsData_t out = { 0 };
    s_usLastUbx = 0U - 900000U;
    TEST_ASSERT_FALSE (Gps_IsDataReady (NULL));
    (void)Gps_Read (NULL, false, &out);
    TEST_ASSERT_EQUAL_UINT32 (0U, s_TxLen);
}

static void test_FrameAfterSilence_IsReadNotReconfigured (void) {
    /* Any checksum-valid frame counts, a no-fix one included: a receiver
     * without a fix is still configured. */
    GpsData_t out = { 0 };
    s_usLastUbx = 0U - 1000000U;
    Feed (GOLDEN_PVT_NO_FIX, sizeof (GOLDEN_PVT_NO_FIX));
    (void)Gps_Read (NULL, false, &out);
    TEST_ASSERT_EQUAL_UINT32 (0U, s_TxLen);
    TEST_ASSERT_EQUAL_UINT32 (0U, s_usLastUbx);
    TEST_ASSERT_FALSE (Gps_IsDataReady (NULL));
}

static void test_ConfigIsNotRepeatedWithinRetryPeriod (void) {
    GpsData_t out = { 0 };
    FeedText ("$GPGSV,1,1,01,03,,,07*7C\r\n");
    (void)Gps_Read (NULL, false, &out);
    uint32_t const sent = s_TxLen;
    TEST_ASSERT_GREATER_THAN_UINT32 (0U, sent);

    FeedText ("$GNVTG,,T,,M,0.012,N,0.022,K,A*3E\r\n");
    (void)Gps_Read (NULL, false, &out);
    TEST_ASSERT_EQUAL_UINT32 (sent, s_TxLen);
}

static void test_ConfiguredOutput_SendsNothing (void) {
    /* NAV-PVT is all a configured receiver and the SIL ever send. */
    GpsData_t out = { 0 };
    Feed (GOLDEN_PVT, sizeof (GOLDEN_PVT));
    TEST_ASSERT_EQUAL (eSTATUS_SUCCESS, Gps_Read (NULL, false, &out));
    TEST_ASSERT_EQUAL_UINT32 (0U, s_TxLen);
}

static void test_NullArgs_AreRejected (void) {
    TEST_ASSERT_EQUAL (eSTATUS_NULL_ARG, Gps_Read (NULL, false, NULL));
    TEST_ASSERT_EQUAL (eSTATUS_NULL_ARG, Ublox_Init (NULL, NULL));
}

int main (void) {
    UNITY_BEGIN ();
    RUN_TEST (test_NoFrame_UpdateFails);
    RUN_TEST (test_PartialFrame_IsNotReadyUntilLastByte);
    RUN_TEST (test_LeadingGarbage_IsResynced);
    RUN_TEST (test_ByteAtATime_MatchesBulkDelivery);
    RUN_TEST (test_NavPvt_PopulatesOutData);
    RUN_TEST (test_NoFixFrame_IsNotReportedAsAFix);
    RUN_TEST (test_FixWithoutGnssFixOk_IsNotAFix);
    RUN_TEST (test_NextFrameArriving_DoesNotCorruptLatest);
    RUN_TEST (test_BadChecksum_IsRejected);
    RUN_TEST (test_OtherMessage_DoesNotPublish);
    RUN_TEST (test_OversizeFrame_IsDroppedAndResynced);
    RUN_TEST (test_CompleteFrame_RaisesSignalOnce);
    RUN_TEST (test_ByteAtATime_RaisesOneSignalPerFrame);
    RUN_TEST (test_Nmea_RaisesNoSignalButIsReady);
    RUN_TEST (test_NoSignal_StillAssembles);
    RUN_TEST (test_NmeaSentence_SendsConfig);
    RUN_TEST (test_Silence_SendsConfig);
    RUN_TEST (test_BriefSilence_SendsNothing);
    RUN_TEST (test_FrameAfterSilence_IsReadNotReconfigured);
    RUN_TEST (test_ConfigIsNotRepeatedWithinRetryPeriod);
    RUN_TEST (test_ConfiguredOutput_SendsNothing);
    RUN_TEST (test_NullArgs_AreRejected);
    return UNITY_END ();
}
