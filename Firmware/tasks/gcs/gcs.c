#include "hal.h"
#include "target.h"

#include "core/core.h"

#include "tasks/gcs/gcs.h"
#include "tasks/gcs/command.h"
#include "drivers/serial/uart.h"
#include "drivers/usb/usb.h"

#include "FreeRTOS.h"
#include "task.h"
#include "stream_buffer.h"

#define GCS_MAGIC0    0xAAU
#define GCS_MAGIC1    0x55U

#define GCS_RX_STREAM 512U
#define GCS_TX_RING   2560U

typedef enum { GCS_LINK_UART, GCS_LINK_USB } GcsLinkKind_t;

typedef struct {
    GcsLinkKind_t kind;
    uart_id_t uartId;     // UART links
    uint32_t baudRate;    // UART links
} GcsLinkCfg_t;

/* The board's links. Every byte goes out on each of them, and a command is
 * accepted from any. One baud rate per link for every build, owned by the
 * board: it used to be overridden under SIM_HIL, which meant the same number
 * lived in two places and could drift. */
static GcsLinkCfg_t const s_linkCfgs[] = {
    { GCS_LINK_UART, BRD_GET_UART_ID (GCS), BRD_GET_BAUD_RATE (GCS) },
#if defined(GCS_TELEM_UART)
    { GCS_LINK_UART, BRD_GET_UART_ID (GCS_TELEM), BRD_GET_BAUD_RATE (GCS_TELEM) },
#endif
#if defined(GCS_USB)
    { .kind = GCS_LINK_USB },
#endif
};
#define GCS_NUM_LINKS (sizeof (s_linkCfgs) / sizeof (s_linkCfgs[0]))

typedef enum { ST_MAGIC0, ST_MAGIC1, ST_ID, ST_LEN, ST_PAYLOAD, ST_CRC } RxState_t;

typedef struct {
    RxState_t state;
    uint8_t id;
    uint8_t len;
    uint8_t idx;
    uint8_t crc;   // over id, len and the payload so far
    uint8_t payload[GCS_MAX_PAYLOAD];
} GcsDeframer_t;

typedef struct {
    UartPort_t port;      // UART links
    UsbPort_t usbPort;    // the USB link
    StreamBufferHandle_t rxStream;
    GcsDeframer_t rx;
    volatile uint32_t droppedBytes;
    /* Every frame shares the port's bulk ring, in order. Not the priority ring
     * as well: the reader empties that first, between any two bytes, so a
     * frame written there lands inside whatever frame the bulk ring is sending
     * (Uart_t in uart.h) and both fail their CRC. */
    uint8_t txRing[GCS_TX_RING];
} GcsLink_t;

static GcsLink_t s_links[GCS_NUM_LINKS];
static TaskHandle_t s_rxTask;
static TaskHandle_t s_txTask;

/* CRC-8 (polynomial 0x07, initial value 0) over msg_id, len and payload. It
 * matches the CRC on the PC side. Continues from crc, so a frame is checked as
 * its pieces arrive rather than gathered into one buffer first. */
static uint8_t GcsCrc8 (uint8_t crc, uint8_t const* pData, uint32_t len) {
    for (uint32_t i = 0; i < len; ++i) {
        crc ^= pData[i];
        for (uint8_t b = 0; b < 8U; ++b) {
            crc = (crc & 0x80U) ? (uint8_t)((crc << 1) ^ 0x07U) : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

/* Each link has its own stream, so a byte keeps its link; the RX task is told
 * to look at all of them. Before that task has started the notify is skipped,
 * and its first pass reads what came in meanwhile. */
static void Gcs_RxIsr (void* ctx, uint8_t const* pData, uint32_t len) {
    GcsLink_t* pLink = (GcsLink_t*)ctx;
    BaseType_t woken = pdFALSE;
    (void)xStreamBufferSendFromISR (pLink->rxStream, pData, len, &woken);
    if (s_rxTask != NULL) {
        vTaskNotifyGiveFromISR (s_rxTask, &woken);
    }
    portYIELD_FROM_ISR (woken);
}

// The USB link's receive, from the USB task rather than an ISR.
static void Gcs_UsbRx (void* ctx, uint8_t const* pData, uint32_t len) {
    GcsLink_t* pLink = (GcsLink_t*)ctx;
    (void)xStreamBufferSend (pLink->rxStream, pData, len, 0U);
    if (s_rxTask != NULL) {
        (void)xTaskNotifyGive (s_rxTask);
    }
}

/*
 * Before vTaskStartScheduler() the TC interrupt may be masked, so the send
 * paths flush what they queued by polling. That covers every LOG_* in main()'s
 * init sequence with no special casing at the call sites.
 */
static bool Gcs_SchedulerRunning (void) {
    return xTaskGetSchedulerState () == taskSCHEDULER_RUNNING;
}

static void Gcs_NotifyTx (void) {
    if (s_txTask != NULL) {
        (void)xTaskNotifyGive (s_txTask);
    }
}

eSTATUS_t Gcs_Init (void) {

    bool created = true;
    for (uint32_t i = 0; i < GCS_NUM_LINKS; ++i) {
        s_links[i].rxStream = xStreamBufferCreate (GCS_RX_STREAM, 1U);
        created             = created && (s_links[i].rxStream != NULL);
    }

    /* Undo the BASEPRI mask that the creates above leave behind. See the
     * comment in Spi_InitSystem() for why a critical section taken before the
     * scheduler starts never unmasks on exit. This function only survived
     * without it by running after the last pre-scheduler HAL_Delay. That is not
     * a property worth depending on, since the next thing added to main() can
     * silently break it. It comes before the check below so that a failed
     * create still returns with interrupts on, and CriticalErrorHandler() can
     * use the tick. */
    portENABLE_INTERRUPTS ();

    if (!created) {
        return eSTATUS_FAILURE;
    }

    for (uint32_t i = 0; i < GCS_NUM_LINKS; ++i) {
        GcsLink_t* pLink = &s_links[i];
        if (s_linkCfgs[i].kind == GCS_LINK_USB) {
            // The stack itself starts in the USB task (Gcs_UsbStart).
            pLink->usbPort.cfg.rxCallback     = Gcs_UsbRx;
            pLink->usbPort.cfg.rxCtx          = pLink;
            pLink->usbPort.cfg.irqPriority    = 6U;
            pLink->usbPort.cfg.pTxBuf         = pLink->txRing;
            pLink->usbPort.cfg.txSize         = sizeof (pLink->txRing);
            if (STATUS_FAIL (UsbPort_Init (&pLink->usbPort))) {
                return eSTATUS_FAILURE;
            }
            continue;
        }
        pLink->port.cfg.id             = s_linkCfgs[i].uartId;
        pLink->port.cfg.baudRate       = s_linkCfgs[i].baudRate;
        pLink->port.cfg.rxCallback     = Gcs_RxIsr;
        pLink->port.cfg.rxCtx          = pLink;
        pLink->port.cfg.irqPriority    = 6U;
        pLink->port.cfg.pTxBuf         = pLink->txRing;
        pLink->port.cfg.txSize         = sizeof (pLink->txRing);
        if (STATUS_FAIL (UartPort_Init (&pLink->port))) {
            return eSTATUS_FAILURE;
        }
    }

    return LoggerAddSink (Gcs_SendLog);
}

eSTATUS_t Gcs_UsbStart (void) {
    return Usb_Start ();
}

void Gcs_UsbUpdate (void) {
    Usb_Update ();
}

uint32_t Gcs_GetDroppedBytes (void) {
    uint32_t total = 0U;
    for (uint32_t i = 0; i < GCS_NUM_LINKS; ++i) {
        total += s_links[i].droppedBytes;
    }
    return total;
}

/* --- TX -------------------------------------------------------------------- */

static uint32_t Gcs_LinkRoom (uint32_t i) {
    GcsLink_t* pLink = &s_links[i];
    if (s_linkCfgs[i].kind == GCS_LINK_USB) {
        return UsbPort_TxFree (&pLink->usbPort);
    }
    return UartPort_TxFree (&pLink->port);
}

static void Gcs_LinkWrite (uint32_t i, uint8_t const* pData, uint32_t len) {
    GcsLink_t* pLink = &s_links[i];
    if (s_linkCfgs[i].kind == GCS_LINK_USB) {
        (void)UsbPort_Write (&pLink->usbPort, pData, len);
    } else {
        (void)UartPort_Write (&pLink->port, pData, len);
    }
}

/*
 * One frame to one link, all or nothing, so a link with no room (a radio
 * holding CTS) drops it without touching the others.
 *
 * Written straight into the link's ring in three pieces, header, payload and
 * CRC, so no sender holds a copy of the frame and a sender's stack does not
 * grow with GCS_MAX_PAYLOAD. The room check covers all three: only the ISR
 * takes bytes out, so the room seen under the lock is still there. Several
 * tasks write the same rings, so that is a critical section: at most a
 * 260-byte log record, about a microsecond of copying with interrupts masked.
 */
static eSTATUS_t Gcs_SendTo (uint32_t i, uint8_t msgId, uint8_t const* pPayload, uint8_t len) {

    uint8_t const head[4] = { GCS_MAGIC0, GCS_MAGIC1, msgId, len };
    uint8_t const crc     = GcsCrc8 (GcsCrc8 (0U, &head[2], 2U), pPayload, len);
    uint32_t const size   = sizeof (head) + len + 1U;

    GcsLink_t* pLink   = &s_links[i];
    bool const running = Gcs_SchedulerRunning ();
    if (running) {
        taskENTER_CRITICAL ();
    }
    bool const fits = Gcs_LinkRoom (i) >= size;
    if (fits) {
        Gcs_LinkWrite (i, head, sizeof (head));
        if (len) {
            Gcs_LinkWrite (i, pPayload, len);
        }
        Gcs_LinkWrite (i, &crc, 1U);
    }
    if (running) {
        taskEXIT_CRITICAL ();
    } else if (s_linkCfgs[i].kind == GCS_LINK_UART) {
        UartPort_FlushPolled (&pLink->port);
    }
    if (!fits) {
        pLink->droppedBytes += size;
        return eSTATUS_FAILURE;
    }
    return eSTATUS_SUCCESS;
}

// To every link; SUCCESS if any took it.
static eSTATUS_t Gcs_Send (uint8_t msgId, uint8_t const* pPayload, uint8_t len) {

    eSTATUS_t result = eSTATUS_FAILURE;
    for (uint32_t i = 0; i < GCS_NUM_LINKS; ++i) {
        if (STATUS_OK (Gcs_SendTo (i, msgId, pPayload, len))) {
            result = eSTATUS_SUCCESS;
        }
    }
    return result;
}

void Gcs_SendLog (uint8_t const* pRecord, uint32_t len) {

    if (!pRecord || !len || len > UINT8_MAX) {
        return;
    }
    (void)Gcs_Send (GCS_MSG_LOG, pRecord, (uint8_t)len);
    Gcs_NotifyTx ();
}

eSTATUS_t Gcs_SendFrame (uint8_t msgId, uint8_t const* pPayload, uint8_t len) {

    if (len > GCS_MAX_PAYLOAD || (!pPayload && len)) {
        return eSTATUS_FAILURE;
    }
    /* The producer never waits on a UART: each ISR sends the frame after this returns. */
    return Gcs_Send (msgId, pPayload, len);
}

/*
 * Woken by every log line, it drains the other core's log ring through the
 * sinks. A no-op single-core. The UART ISRs send everything else.
 *
 * MUST NOT LOG: the line would wake this task again, and it would log again.
 * vApplicationStackOverflowHook follows the same rule, and so does the
 * telemetry this task also sends.
 */
void Gcs_TxUpdate (uint32_t timeoutTicks) {

    /* The caller is the TX task; record it so producers can wake us. */
    if (s_txTask == NULL) {
        s_txTask = xTaskGetCurrentTaskHandle ();
    }

    (void)ulTaskNotifyTake (pdTRUE, (TickType_t)timeoutTicks);
    (void)SyncProcessTasks ();
}

/*
 * Panic path: flush synchronously so a halt does not swallow the diagnosis that
 * explains it. Overrides the weak no-op in core_shared.c, which lets core/ stay
 * free of any dependency on drivers/.
 */
void CriticalErrorFlushHook (void) {
    for (uint32_t i = 0; i < GCS_NUM_LINKS; ++i) {
        if (s_linkCfgs[i].kind == GCS_LINK_UART) {
            UartPort_FlushPolled (&s_links[i].port);
        }
    }
}

/* --- RX -------------------------------------------------------------------- */

/* Advances one link's deframer by a byte. A complete command whose CRC checks
 * out is run the same whichever link it came in on. */
static void Gcs_Deframe (GcsDeframer_t* pRx, uint8_t byte) {

    switch (pRx->state) {
    case ST_MAGIC0:
        pRx->state = (byte == GCS_MAGIC0) ? ST_MAGIC1 : ST_MAGIC0;
        break;
    case ST_MAGIC1:
        pRx->state = (byte == GCS_MAGIC1) ? ST_ID :
                                            ((byte == GCS_MAGIC0) ? ST_MAGIC1 : ST_MAGIC0);
        break;
    case ST_ID:
        pRx->id    = byte;
        pRx->crc   = GcsCrc8 (0U, &byte, 1U);
        pRx->state = ST_LEN;
        break;
    case ST_LEN:
        pRx->len = byte;
        pRx->idx = 0;
        pRx->crc = GcsCrc8 (pRx->crc, &byte, 1U);
        if (pRx->len > GCS_MAX_PAYLOAD) {
            pRx->state = ST_MAGIC0; /* bogus length, resync */
        } else {
            pRx->state = (pRx->len == 0) ? ST_CRC : ST_PAYLOAD;
        }
        break;
    case ST_PAYLOAD:
        pRx->payload[pRx->idx++] = byte;
        pRx->crc                 = GcsCrc8 (pRx->crc, &byte, 1U);
        if (pRx->idx >= pRx->len) {
            pRx->state = ST_CRC;
        }
        break;
    case ST_CRC:
        if (pRx->crc == byte && pRx->id == GCS_MSG_COMMAND) {
            Command_OnFrame (pRx->payload, pRx->len);
        }
        pRx->state = ST_MAGIC0;
        break;
    default: pRx->state = ST_MAGIC0; break;
    }
}

/*
 * Blocks until some link has received, then runs every link's bytes through
 * its own deframer. A notify that lands while this drains makes the next wait
 * return at once, so no byte is left waiting for the one after it.
 */
void Gcs_RxUpdate (void) {

    if (s_rxTask == NULL) {
        s_rxTask = xTaskGetCurrentTaskHandle ();
    }
    (void)ulTaskNotifyTake (pdTRUE, portMAX_DELAY);

    for (uint32_t i = 0; i < GCS_NUM_LINKS; ++i) {
        uint8_t bytes[32];
        size_t n;
        while ((n = xStreamBufferReceive (s_links[i].rxStream, bytes, sizeof (bytes), 0U)) > 0U) {
            for (size_t k = 0; k < n; ++k) {
                Gcs_Deframe (&s_links[i].rx, bytes[k]);
            }
        }
    }
}
