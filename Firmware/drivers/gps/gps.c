
#include "core/core.h"

#include "target.h"

#include "drivers/gps/gpsdrv.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#define GPS_UBX_SYNC_1      0xB5U
#define GPS_UBX_SYNC_2      0x62U
#define GPS_UBX_HEADER_LEN  6U // sync, class, id, length
#define GPS_UBX_OVERHEAD    8U // header plus the two checksum bytes
#define GPS_UBX_CLASS_NAV   0x01U
#define GPS_UBX_ID_PVT      0x07U
#define GPS_UBX_NAV_PVT_LEN 92U
#define GPS_NMEA_START      '$'

/* The largest frame worth assembling is NAV-PVT. Anything longer is dropped at
 * its header, so the buffer is sized by the one message the driver reads. */
#define GPS_FRAME_MAX       (GPS_UBX_NAV_PVT_LEN + GPS_UBX_OVERHEAD)
#define GPS_CONFIG_MAX_LEN  20U

/* A frame takes ~30 ms at 9600, so the gap lets each one leave the port's
 * ring before the next is queued. The gap after CFG-PRT is also the time the
 * receiver gets to change baud. */
#define GPS_CONFIG_GAP_MS   80U
#define GPS_CONFIG_RETRY_US 5000000U

/* Ten epochs at 10 Hz. A configured receiver sends NAV-PVT every epoch, fix or
 * no fix, so this much silence means it is not talking UBX at our baud. */
#define GPS_SILENCE_US      1000000U

/* The receiver boots at its factory 9600 baud, and the CFG-PRT below moves it to
 * GPS_UBX_BAUD. The description's uart.baud is the port's rate after that move,
 * and Ublox_Init refuses a description where the two differ. */
#define GPS_DEFAULT_BAUD    9600U
#define GPS_UBX_BAUD        38400U

typedef struct GpsUart_s {
    UartPort_t port;
    uint8_t txBuf[2U * (GPS_CONFIG_MAX_LEN + GPS_UBX_OVERHEAD)];
} GpsUart_t;

/*
 * u-blox M8 (BN-880): one UBX-NAV-PVT per fix at 10 Hz, and no NMEA. NAV-PVT is
 * 100 bytes on the wire, so 10 Hz needs 1000 bytes/s. That is more than the 960
 * bytes/s the receiver's default 9600 baud carries, hence 38400. KnownIssues
 * 1.24 explains why 10 Hz.
 *
 * CFG-PRT goes LAST, because it moves the receiver off the baud the frames
 * before it were sent at.
 *
 * The receiver keeps this in RAM and loses it on a power cycle. After that it
 * talks NMEA at 9600, which reads as noise at 38400. So the trigger for
 * sending it is silence (no valid UBX for GPS_SILENCE_US), not the NMEA itself,
 * and Gps_ConfigureReceiver sends it at both bauds.
 */
typedef struct {
    uint8_t cls;
    uint8_t id;
    uint8_t len;
    uint8_t payload[GPS_CONFIG_MAX_LEN];
} GpsUbxConfig_t;

static GpsUbxConfig_t const s_UbxConfig[] = {
    // CFG-RATE: 100 ms measurement period, one solution per measurement, GPS time.
    { 0x06U, 0x08U, 6U, { 0x64U, 0x00U, 0x01U, 0x00U, 0x01U, 0x00U } },
    // CFG-MSG: NAV-PVT on the current port, every solution.
    { 0x06U, 0x01U, 3U, { GPS_UBX_CLASS_NAV, GPS_UBX_ID_PVT, 0x01U } },
    // CFG-PRT: UART1, 8N1 at GPS_UBX_BAUD, UBX in and UBX out only.
    { 0x06U, 0x00U, 20U, { 0x01U, 0x00U, 0x00U, 0x00U, 0xD0U, 0x08U, 0x00U, 0x00U,
                           (uint8_t)(GPS_UBX_BAUD & 0xFFU), (uint8_t)((GPS_UBX_BAUD >> 8U) & 0xFFU),
                           (uint8_t)((GPS_UBX_BAUD >> 16U) & 0xFFU), (uint8_t)(GPS_UBX_BAUD >> 24U),
                           0x01U, 0x00U, 0x01U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U } },
};

/*
 * The ISR assembles into s_AssemblyBuffer, which only it touches, and publishes
 * each finished frame into s_LatestUbxFrame under a sequence lock. This is the
 * same arrangement as drivers/rx/crsf.c. The next frame can start landing while
 * Gps_Task is still decoding this one.
 *
 * s_UbxSeq is odd while the ISR is writing s_LatestUbxFrame, and each completed
 * publish bumps it by two.
 */
FJ_DEFINE_SHARED (uint8_t, s_AssemblyBuffer[GPS_FRAME_MAX]) = { 0 };
FJ_DEFINE_SHARED (uint8_t, s_LatestUbxFrame[GPS_FRAME_MAX])    = { 0 };
FJ_DEFINE_SHARED (uint32_t, s_UbxIndex)                   = 0;
FJ_DEFINE_SHARED (uint32_t, s_LatestUbxLen)                    = 0;
FJ_DEFINE_SHARED (uint32_t volatile, s_UbxSeq)            = 0;
FJ_DEFINE_SHARED (uint32_t, s_ConsumedUbxSeq)             = 0;
/* The ISR sets this when an NMEA sentence starts, which means a receiver at our
 * baud that has lost its protocol setting. The task clears it when it acts on it. */
FJ_DEFINE_SHARED (bool volatile, s_SawNmea) = false;

/* The writer is an ISR and the reader is a task on the same core, so the
 * ordering only has to survive the compiler. A signal fence is enough; no
 * hardware barrier is needed. */
#define GPS_FENCE() __atomic_signal_fence (__ATOMIC_SEQ_CST)

/* These live at file scope, not on GpsUart_t, because UartRxCallback_t carries
 * no ctx. The RX handler can only reach state that lives beside the assembler
 * it feeds. */
FJ_DEFINE_SHARED (STATIC DataReadySignal_t, s_Signal) = { 0 };
FJ_DEFINE_SHARED (STATIC UartPort_t*, s_pGpsPort) = NULL;
FJ_DEFINE_SHARED (STATIC bool, s_HasSentConfig)   = false;
FJ_DEFINE_SHARED (STATIC uint32_t, s_usLastConfig) = 0;
/* When the last checksum-valid UBX frame was read. */
FJ_DEFINE_SHARED (STATIC uint32_t, s_usLastUbx) = 0;

STATIC void Gps_DataReceivedHandler (void* ctx, uint8_t const* pData, uint32_t size) {
    (void)ctx;
    /* The UART ISR currently hands over one byte at a time (uart.c), but the
     * signature promises a run of them. Honour it, or a batching ISR would
     * silently drop all but the first byte. */
    for (uint32_t i = 0; i < size; ++i) {

        uint8_t byte = pData[i];

        if (s_UbxIndex == 0U) {
            if (byte == GPS_UBX_SYNC_1) {
                s_AssemblyBuffer[s_UbxIndex++] = byte;
            } else if (byte == (uint8_t)GPS_NMEA_START) {
                /* NMEA is ASCII, so 0xB5 never appears inside it and a '$'
                 * outside a frame is the start of a sentence. This does not
                 * signal the task: its poll timeout finds the flag, and a
                 * signal would restamp the fix time. */
                s_SawNmea = true;
            }
            continue;
        }
        if (s_UbxIndex == 1U) {
            if (byte == GPS_UBX_SYNC_2) {
                s_AssemblyBuffer[s_UbxIndex++] = byte;
            } else {
                s_UbxIndex = (byte == GPS_UBX_SYNC_1) ? 1U : 0U;
            }
            continue;
        }

        s_AssemblyBuffer[s_UbxIndex++] = byte;
        if (s_UbxIndex < GPS_UBX_HEADER_LEN) {
            continue;
        }
        uint32_t frameLen = GPS_UBX_OVERHEAD + ((uint32_t)s_AssemblyBuffer[4] |
                                                ((uint32_t)s_AssemblyBuffer[5] << 8U));
        if (frameLen > GPS_FRAME_MAX) {
            s_UbxIndex = 0;
            continue;
        }
        if (s_UbxIndex == frameLen) {
            s_UbxSeq++;
            GPS_FENCE ();
            memcpy (s_LatestUbxFrame, s_AssemblyBuffer, frameLen);
            s_LatestUbxLen = frameLen;
            GPS_FENCE ();
            s_UbxSeq++;
            s_UbxIndex = 0;
            /* For this receiver, a whole frame is what "a sample landed" means.
             * Signalling per byte would wake the task 100 times for one fix. */
            if (s_Signal.Notify) {
                s_Signal.Notify (s_Signal.ctx);
            }
        }
    }
}

/* Rate-limited, so a board with no receiver fitted pays for one attempt every
 * GPS_CONFIG_RETRY_US rather than one per poll. */
static bool Gps_ConfigDue (void) {

    uint32_t const usNow = GetMicroseconds ();
    bool const lost      = s_SawNmea || ((usNow - s_usLastUbx) >= GPS_SILENCE_US);
    bool const retry     = !s_HasSentConfig || ((usNow - s_usLastConfig) >= GPS_CONFIG_RETRY_US);
    return lost && retry;
}

STATIC bool Gps_IsDataReady (void* ctx) {

    (void)ctx;
    return (s_UbxSeq != s_ConsumedUbxSeq) || Gps_ConfigDue ();
}

// 8-bit Fletcher over class, id, length and payload (u-blox M8 spec 32.4).
static void Gps_UbxChecksum (uint8_t const* pBody, uint32_t len, uint8_t* pCkA, uint8_t* pCkB) {
    uint8_t a = 0;
    uint8_t b = 0;
    for (uint32_t i = 0; i < len; ++i) {
        a = (uint8_t)(a + pBody[i]);
        b = (uint8_t)(b + a);
    }
    *pCkA = a;
    *pCkB = b;
}

static void Gps_SetBaud (uint32_t baud) {

    s_pGpsPort->cfg.baudRate = baud;
    (void)UartPort_Init (s_pGpsPort);
}

static void Gps_SendConfig (void) {

    for (uint32_t i = 0; i < (sizeof (s_UbxConfig) / sizeof (s_UbxConfig[0])); ++i) {
        GpsUbxConfig_t const* pCfg = &s_UbxConfig[i];
        uint8_t frame[GPS_CONFIG_MAX_LEN + GPS_UBX_OVERHEAD];
        frame[0] = GPS_UBX_SYNC_1;
        frame[1] = GPS_UBX_SYNC_2;
        frame[2] = pCfg->cls;
        frame[3] = pCfg->id;
        frame[4] = pCfg->len;
        frame[5] = 0U;
        memcpy (&frame[GPS_UBX_HEADER_LEN], pCfg->payload, pCfg->len);
        uint32_t const bodyLen = 4U + pCfg->len;
        Gps_UbxChecksum (&frame[2], bodyLen, &frame[2U + bodyLen], &frame[3U + bodyLen]);
        (void)UartPort_Write (s_pGpsPort, frame, pCfg->len + GPS_UBX_OVERHEAD);
        Delay (GPS_CONFIG_GAP_MS);
    }
}

/*
 * Sent at 9600 first, for a receiver at its defaults: a power-up, or a brownout
 * in flight. Then again at 38400, for one already moved there that has lost the
 * rest. The port stays at 38400. Whichever copy the receiver cannot hear is
 * noise to it, and is ignored.
 */
static void Gps_ConfigureReceiver (void) {

    s_HasSentConfig = true;
    s_usLastConfig  = GetMicroseconds ();
    s_SawNmea       = false;

    LOG_INFO ("GPS receiver not talking UBX; sending 10 Hz NAV-PVT config");
    Gps_SetBaud (GPS_DEFAULT_BAUD);
    Gps_SendConfig ();
    Gps_SetBaud (GPS_UBX_BAUD);
    Gps_SendConfig ();
}

static uint32_t Gps_U4 (uint8_t const* p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8U) | ((uint32_t)p[2] << 16U) | ((uint32_t)p[3] << 24U);
}

static int32_t Gps_I4 (uint8_t const* p) {
    return (int32_t)Gps_U4 (p);
}

STATIC eSTATUS_t Gps_Read (void* ctx, bool forcePolling, GpsData_t* pOutData) {

    (void)ctx;
    (void)forcePolling;
    if (!pOutData) {
        return eSTATUS_NULL_ARG;
    }

    /* Never reconfigure with a frame waiting. That frame means the receiver is
     * talking again, and it gets read first. */
    if ((s_UbxSeq == s_ConsumedUbxSeq) && Gps_ConfigDue ()) {
        Gps_ConfigureReceiver ();
    }

    uint8_t frame[GPS_FRAME_MAX];
    uint32_t len;
    uint32_t seq;
    do {
        seq = s_UbxSeq;
        if (seq == s_ConsumedUbxSeq) {
            return eSTATUS_UNSUPPORTED;
        }
        GPS_FENCE ();
        len = s_LatestUbxLen;
        memcpy (frame, s_LatestUbxFrame, sizeof (frame));
        GPS_FENCE ();
    } while (((seq & 1U) != 0U) || (seq != s_UbxSeq));
    s_ConsumedUbxSeq = seq;

    uint8_t ckA;
    uint8_t ckB;
    Gps_UbxChecksum (&frame[2], len - 4U, &ckA, &ckB);
    if ((ckA != frame[len - 2U]) || (ckB != frame[len - 1U])) {
        return eSTATUS_FAILURE;
    }
    s_usLastUbx = GetMicroseconds ();

    /* ACKs to the config, and anything else a receiver sends, are not fixes:
     * only SUCCESS publishes (devices/gps.c). */
    if ((frame[2] != GPS_UBX_CLASS_NAV) || (frame[3] != GPS_UBX_ID_PVT) ||
        (len != (GPS_UBX_NAV_PVT_LEN + GPS_UBX_OVERHEAD))) {
        return eSTATUS_UNSUPPORTED;
    }

    /* Offsets are the M8 protocol spec's NAV-PVT payload offsets. */
    uint8_t const* p = &frame[GPS_UBX_HEADER_LEN];
    uint8_t const fixType = p[20];
    bool const gnssFixOk  = (p[21] & 0x01U) != 0U;
    pOutData->satellitesInUse = p[23];

    /* gnssFixOK is the receiver's own verdict that the fix is inside its DOP
     * and accuracy masks; fixType alone reports 3D for a fix it has rejected.
     * 4 is GNSS plus dead reckoning, which the M8N does not do but is still a
     * GNSS fix. A no-fix frame must not read as a fix at 0,0. */
    if (!gnssFixOk || (fixType < 2U) || (fixType > 4U)) {
        pOutData->fixType = 0U;
        return eSTATUS_UNSUPPORTED;
    }
    pOutData->fixType   = (fixType == 2U) ? 2U : 3U;
    int32_t const lon   = Gps_I4 (&p[24]);   // 1e-7 deg
    int32_t const lat   = Gps_I4 (&p[28]);
    int32_t const hMsl  = Gps_I4 (&p[36]);   // mm
    uint32_t const hAcc = Gps_U4 (&p[40]);   // mm
    uint32_t const vAcc = Gps_U4 (&p[44]);
    pOutData->longitude = (double)lon * 1e-7;
    pOutData->latitude  = (double)lat * 1e-7;
    pOutData->altitude  = (float)hMsl * 1e-3F;
    pOutData->hAcc      = (float)hAcc * 1e-3F;
    pOutData->vAcc      = (float)vAcc * 1e-3F;
    for (uint32_t i = 0; i < 3U; ++i) {
        int32_t const vel   = Gps_I4 (&p[48U + (4U * i)]);   // mm/s
        pOutData->velNed[i] = (float)vel * 1e-3F;
    }
    pOutData->usLastFix = GetMicroseconds ();
    return eSTATUS_SUCCESS;
}

eSTATUS_t Ublox_Init (SerialDeviceDesc_t const* pDev, GpsDriver_t* pOutDriver) {

    if (!pDev || !pOutDriver) {
        return eSTATUS_NULL_ARG;
    }

    if (!BUS_ID_IS_UART (pDev->busId) || (pDev->uart.baud != GPS_UBX_BAUD)) {
        LOG_ERROR ("%s: needs a UART at %u baud, the rate CFG-PRT moves the receiver to", pDev->name,
                   (unsigned)GPS_UBX_BAUD);
        return eSTATUS_INVALID_ARG;
    }

    /* No memset of pOutDriver: cfg is the caller's input and lives in the same
     * struct, so clearing it here would erase what this function is reading. */
    pOutDriver->ctx = Allocate(sizeof(GpsUart_t));
    if (!pOutDriver->ctx) {
        return eSTATUS_FAILURE;
    }

    /* This must come before UartPort_Init, which enables the RX interrupt.
     * Assigning it afterwards races the first byte, and a frame that completes
     * in that window is assembled but never signalled. */
    s_Signal = pOutDriver->cfg.signal;

    GpsUart_t* pGpsUart = (GpsUart_t*)pOutDriver->ctx;
    pGpsUart->port.cfg.id       = (uart_id_t)UART_BUS_ID_TO_IDX (pDev->busId);
    pGpsUart->port.cfg.baudRate = pDev->uart.baud;
    /* The signal owns this priority, because its Notify is what runs at it and
     * what has to stay at or below the kernel's syscall ceiling. With no
     * signal, 5 only keeps the polling build where it already was. */
    pGpsUart->port.cfg.irqPriority = s_Signal.Notify ? s_Signal.irqPriority : 5;
    pGpsUart->port.cfg.rxCallback  = Gps_DataReceivedHandler;
    pGpsUart->port.cfg.pTxBuf         = pGpsUart->txBuf;
    pGpsUart->port.cfg.txSize         = sizeof (pGpsUart->txBuf);
    pGpsUart->port.cfg.pTxPriorityBuf = NULL;
    pGpsUart->port.cfg.txPrioritySize = 0U;
    if (UartPort_Init (&pGpsUart->port) != eSTATUS_SUCCESS) {
        LOG_ERROR ("%s: failed to initialize its UART port", pDev->name);
        return eSTATUS_FAILURE;
    }
    s_pGpsPort  = &pGpsUart->port;
    s_usLastUbx = GetMicroseconds ();

    pOutDriver->Read        = Gps_Read;
    pOutDriver->IsDataReady = Gps_IsDataReady;
    return eSTATUS_SUCCESS;
}
