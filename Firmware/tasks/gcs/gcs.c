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

#include <string.h>

#define GCS_MAGIC0    0xAAU
#define GCS_MAGIC1    0x55U

#define GCS_RX_STREAM 512U
#define GCS_TX_FRAMES 512U
#define GCS_TX_TEXT   2048U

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
    uint8_t payload[GCS_MAX_PAYLOAD];
} GcsDeframer_t;

typedef struct {
    UartPort_t port;      // UART links
    UsbPort_t usbPort;    // the USB link
    StreamBufferHandle_t rxStream;
    GcsDeframer_t rx;
    volatile uint32_t droppedBytes;
    /* Frames ride the port's priority ring, so each goes out whole and ahead of
     * any text. See Uart_t in uart.h. */
    uint8_t frameRing[GCS_TX_FRAMES];
    uint8_t textRing[GCS_TX_TEXT];
} GcsLink_t;

static GcsLink_t s_links[GCS_NUM_LINKS];
static TaskHandle_t s_rxTask;
static TaskHandle_t s_txTask;

/* CRC-8 (polynomial 0x07, initial value 0) over msg_id, len and payload. It
 * matches the CRC on the PC side. */
static uint8_t GcsCrc8 (uint8_t const* pData, uint32_t len) {
    uint8_t crc = 0U;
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

static void Gcs_LogSink (uint8_t const* pData, uint32_t len) {
    Gcs_SendText (pData, len);
    // TODO: at some point this should be addressed on whether to keep this or not
    // for (uint32_t i = 0; i < len; ++i) {
    //     ITM_SendChar (pData[i]);
    // }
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
            pLink->usbPort.cfg.pTxPriorityBuf = pLink->frameRing;
            pLink->usbPort.cfg.txPrioritySize = sizeof (pLink->frameRing);
            pLink->usbPort.cfg.pTxBuf         = pLink->textRing;
            pLink->usbPort.cfg.txSize         = sizeof (pLink->textRing);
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
        pLink->port.cfg.pTxPriorityBuf = pLink->frameRing;
        pLink->port.cfg.txPrioritySize = sizeof (pLink->frameRing);
        pLink->port.cfg.pTxBuf         = pLink->textRing;
        pLink->port.cfg.txSize         = sizeof (pLink->textRing);
        if (STATUS_FAIL (UartPort_Init (&pLink->port))) {
            return eSTATUS_FAILURE;
        }
    }

    return LoggerAddSink (Gcs_LogSink);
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

static eSTATUS_t Gcs_LinkWrite (uint32_t i, bool frame, uint8_t const* pData, uint32_t len) {
    GcsLink_t* pLink = &s_links[i];
    if (s_linkCfgs[i].kind == GCS_LINK_USB) {
        return frame ? UsbPort_WritePriority (&pLink->usbPort, pData, len) :
                       UsbPort_Write (&pLink->usbPort, pData, len);
    }
    return frame ? UartPort_WritePriority (&pLink->port, pData, len) :
                   UartPort_Write (&pLink->port, pData, len);
}

/*
 * Offers one write to every link, all or nothing on each, so a link with no
 * room (a radio holding CTS) drops it without touching the others. Returns
 * SUCCESS if any link took it.
 *
 * Several tasks write the same rings, so each copy is a critical section. A
 * write is normally one log line or one frame. It can be a whole 4 KB linear
 * block from the logger, a few us of copying with interrupts masked, which the
 * 16-byte RX FIFOs absorb (350 us at 460800).
 */
static eSTATUS_t Gcs_Send (bool frame, uint8_t const* pData, uint32_t len) {

    bool const running = Gcs_SchedulerRunning ();
    eSTATUS_t result   = eSTATUS_FAILURE;
    for (uint32_t i = 0; i < GCS_NUM_LINKS; ++i) {
        GcsLink_t* pLink = &s_links[i];
        if (running) {
            taskENTER_CRITICAL ();
        }
        eSTATUS_t status = Gcs_LinkWrite (i, frame, pData, len);
        if (running) {
            taskEXIT_CRITICAL ();
        } else if (s_linkCfgs[i].kind == GCS_LINK_UART) {
            UartPort_FlushPolled (&pLink->port);
        }

        if (STATUS_OK (status)) {
            result = eSTATUS_SUCCESS;
        } else {
            pLink->droppedBytes += len;
        }
    }
    return result;
}

void Gcs_SendText (uint8_t const* pData, uint32_t len) {

    if (!pData || !len) {
        return;
    }
    (void)Gcs_Send (false, pData, len);
    Gcs_NotifyTx ();
}

eSTATUS_t Gcs_SendFrame (uint8_t msgId, uint8_t const* pPayload, uint8_t len) {

    if (len > GCS_MAX_PAYLOAD || (!pPayload && len)) {
        return eSTATUS_FAILURE;
    }

    uint8_t frame[GCS_MAX_FRAME];
    frame[0] = GCS_MAGIC0;
    frame[1] = GCS_MAGIC1;
    frame[2] = msgId;
    frame[3] = len;
    if (len) {
        memcpy (&frame[4], pPayload, len);
    }
    frame[4 + len]  = GcsCrc8 (&frame[2], (uint32_t)len + 2U); /* over id,len,payload */
    uint32_t total  = (uint32_t)len + 5U;

    /* The producer never waits on a UART: each ISR sends the frame after this returns. */
    return Gcs_Send (true, frame, total);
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
        pRx->state = ST_LEN;
        break;
    case ST_LEN:
        pRx->len = byte;
        pRx->idx = 0;
        if (pRx->len > GCS_MAX_PAYLOAD) {
            pRx->state = ST_MAGIC0; /* bogus length, resync */
        } else {
            pRx->state = (pRx->len == 0) ? ST_CRC : ST_PAYLOAD;
        }
        break;
    case ST_PAYLOAD:
        pRx->payload[pRx->idx++] = byte;
        if (pRx->idx >= pRx->len) {
            pRx->state = ST_CRC;
        }
        break;
    case ST_CRC: {
        /* CRC is over the concatenation (id, len, payload). */
        uint8_t buf[2 + GCS_MAX_PAYLOAD];
        buf[0] = pRx->id;
        buf[1] = pRx->len;
        memcpy (&buf[2], pRx->payload, pRx->len);
        if (GcsCrc8 (buf, (uint32_t)pRx->len + 2U) == byte && pRx->id == GCS_MSG_COMMAND) {
            Command_OnFrame (pRx->payload, pRx->len);
        }
        pRx->state = ST_MAGIC0;
        break;
    }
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
