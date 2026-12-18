#include "hal.h"
#include "target.h"

#include "core/core.h"

#include "tasks/gcs/gcs.h"
#include "tasks/gcs/command.h"
#include "drivers/serial/uart.h"

#include "FreeRTOS.h"
#include "task.h"
#include "stream_buffer.h"

#include <string.h>

/* One baud rate for every build, owned by the board. It used to be overridden under
 * SIM_HIL, which meant the same number lived in two places and could drift. */
#define GCS_BAUD BRD_GET_BAUD_RATE (GCS)

#define GCS_MAGIC0    0xAAU
#define GCS_MAGIC1    0x55U

#define GCS_RX_STREAM 512U
#define GCS_TX_FRAMES 512U
#define GCS_TX_TEXT   2048U

#if BRD_IS_ENABLED(GCS)

static UartPort_t s_port;
static StreamBufferHandle_t s_rxStream;
static TaskHandle_t s_txTask;

/* Frames ride the port's priority ring, so the ISR sends each one whole and
 * ahead of any text. See Uart_t in uart.h. */
static uint8_t s_frameRing[GCS_TX_FRAMES];
static uint8_t s_textRing[GCS_TX_TEXT];

static volatile uint32_t s_droppedBytes;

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

static void Gcs_RxIsr (uint8_t const* pData, uint32_t len) {
    BaseType_t woken = pdFALSE;
    (void)xStreamBufferSendFromISR (s_rxStream, pData, len, &woken);
    portYIELD_FROM_ISR (woken);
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

    s_rxStream = xStreamBufferCreate (GCS_RX_STREAM, 1U);

    /* Undo the BASEPRI mask that the create above leaves behind. See the
     * comment in Spi_InitSystem() for why a critical section taken before the
     * scheduler starts never unmasks on exit. This function only survived
     * without it by running after the last pre-scheduler HAL_Delay. That is not
     * a property worth depending on, since the next thing added to main() can
     * silently break it. It comes before the check below so that a failed
     * create still returns with interrupts on, and CriticalErrorHandler() can
     * use the tick. */
    portENABLE_INTERRUPTS ();

    if (!s_rxStream) {
        return eSTATUS_FAILURE;
    }

    s_port.cfg.id             = BRD_GET_UART_ID (GCS);
    s_port.cfg.baudRate       = GCS_BAUD;
    s_port.cfg.rxCallback     = Gcs_RxIsr;
    s_port.cfg.irqPriority    = 6U;
    s_port.cfg.pTxPriorityBuf = s_frameRing;
    s_port.cfg.txPrioritySize = sizeof (s_frameRing);
    s_port.cfg.pTxBuf         = s_textRing;
    s_port.cfg.txSize         = sizeof (s_textRing);
    if (STATUS_FAIL (UartPort_Init (&s_port))) {
        return eSTATUS_FAILURE;
    }

    return LoggerAddSink (Gcs_LogSink);
}

uint32_t Gcs_GetDroppedBytes (void) {
    return s_droppedBytes;
}

/* --- TX -------------------------------------------------------------------- */

void Gcs_SendText (uint8_t const* pData, uint32_t len) {

    if (!pData || !len) {
        return;
    }

    if (!Gcs_SchedulerRunning ()) {
        (void)UartPort_Write (&s_port, pData, len);
        UartPort_FlushPolled (&s_port);
        return;
    }

    /*
     * Every logging task writes this ring, so the copy is a critical section.
     * A write is normally one log line. It can be a whole 4 KB linear block from
     * the logger, a few us of copying with interrupts masked, which the 16-byte
     * RX FIFOs absorb (350 us at 460800).
     */
    taskENTER_CRITICAL ();
    eSTATUS_t status = UartPort_Write (&s_port, pData, len);
    taskEXIT_CRITICAL ();

    if (STATUS_FAIL (status)) {
        s_droppedBytes += len;
    }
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

    if (!Gcs_SchedulerRunning ()) {
        eSTATUS_t status = UartPort_WritePriority (&s_port, frame, total);
        UartPort_FlushPolled (&s_port);
        return status;
    }

    /* The control task and the sim telemetry task both send frames, so the
     * copy is a critical section, as for text. The producer never waits on
     * the UART: the ISR sends the frame after it returns. */
    taskENTER_CRITICAL ();
    eSTATUS_t status = UartPort_WritePriority (&s_port, frame, total);
    taskEXIT_CRITICAL ();
    return status;
}

/*
 * Woken by every log line, it drains the other core's log ring through the
 * sinks. A no-op single-core. The UART ISR sends everything else.
 *
 * MUST NOT LOG: the line would wake this task again, and it would log again.
 * vApplicationStackOverflowHook follows the same rule.
 */
void Gcs_TxUpdate (void) {

    /* The caller is the TX task; record it so producers can wake us. */
    if (s_txTask == NULL) {
        s_txTask = xTaskGetCurrentTaskHandle ();
    }

    (void)ulTaskNotifyTake (pdTRUE, portMAX_DELAY);
    (void)SyncProcessTasks ();
}

/*
 * Panic path: flush synchronously so a halt does not swallow the diagnosis that
 * explains it. Overrides the weak no-op in core_shared.c, which lets core/ stay
 * free of any dependency on drivers/.
 */
void CriticalErrorFlushHook (void) {
    UartPort_FlushPolled (&s_port);
}

/* --- RX -------------------------------------------------------------------- */

typedef enum { ST_MAGIC0, ST_MAGIC1, ST_ID, ST_LEN, ST_PAYLOAD, ST_CRC } RxState_t;

/*
 * Deframer state. It is at file scope rather than local because the loop that
 * drives it lives in tasks/gcs/. There is exactly one consumer of the RX
 * stream, so a single instance is correct.
 */
static RxState_t s_rxState = ST_MAGIC0;
static uint8_t s_rxId, s_rxLen, s_rxIdx;
static uint8_t s_rxPayload[GCS_MAX_PAYLOAD];

/*
 * Blocks for one inbound byte and advances the deframer. On a complete frame
 * whose CRC checks out, calls the handler registered for its msg id.
 */
void Gcs_RxUpdate (void) {

    uint8_t byte;
    if (xStreamBufferReceive (s_rxStream, &byte, 1U, portMAX_DELAY) != 1U) {
        return;
    }

    {
        RxState_t state = s_rxState;
        uint8_t id = s_rxId, len = s_rxLen, idx = s_rxIdx;
        uint8_t* payload = s_rxPayload;

        switch (state) {
        case ST_MAGIC0:
            state = (byte == GCS_MAGIC0) ? ST_MAGIC1 : ST_MAGIC0;
            break;
        case ST_MAGIC1:
            state = (byte == GCS_MAGIC1) ? ST_ID :
                                           ((byte == GCS_MAGIC0) ? ST_MAGIC1 : ST_MAGIC0);
            break;
        case ST_ID:
            id    = byte;
            state = ST_LEN;
            break;
        case ST_LEN:
            len = byte;
            idx = 0;
            if (len > GCS_MAX_PAYLOAD) {
                state = ST_MAGIC0; /* bogus length, resync */
            } else {
                state = (len == 0) ? ST_CRC : ST_PAYLOAD;
            }
            break;
        case ST_PAYLOAD:
            payload[idx++] = byte;
            if (idx >= len) {
                state = ST_CRC;
            }
            break;
        case ST_CRC: {
            /* CRC is over the concatenation (id, len, payload). */
            uint8_t buf[2 + GCS_MAX_PAYLOAD];
            buf[0] = id;
            buf[1] = len;
            memcpy (&buf[2], payload, len);
            if (GcsCrc8 (buf, (uint32_t)len + 2U) == byte) {
                if (id == GCS_MSG_COMMAND) {
                    Command_OnFrame (payload, len);
                }
            }
            state = ST_MAGIC0;
            break;
        }
        default: state = ST_MAGIC0; break;
        }

        s_rxState = state;
        s_rxId    = id;
        s_rxLen   = len;
        s_rxIdx   = idx;
    }
}

#else /* !BRD_IS_ENABLED(GCS) */

eSTATUS_t Gcs_Init (void) {
    return eSTATUS_SUCCESS;
}
eSTATUS_t Gcs_SendFrame (uint8_t msgId, uint8_t const* pPayload, uint8_t len) {
    FJ_UNUSED (msgId);
    FJ_UNUSED (pPayload);
    FJ_UNUSED (len);
    return eSTATUS_SUCCESS;
}
void Gcs_SendText (uint8_t const* pData, uint32_t len) {
    FJ_UNUSED (pData);
    FJ_UNUSED (len);
}
uint32_t Gcs_GetDroppedBytes (void) {
    return 0U;
}
void Gcs_RxUpdate (void) {
    vTaskDelay (portMAX_DELAY);
}
void Gcs_TxUpdate (void) {
    vTaskDelay (portMAX_DELAY);
}

#endif /* BRD_IS_ENABLED(GCS) */
