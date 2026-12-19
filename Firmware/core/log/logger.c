#include "hal.h"
#include "target.h"

#include "core/core.h"
#include "core/core_shared.h"
#include "core/log/format.h"
#include "core/log/logger.h"

#include "common/ring_buff.h"

#include "flapjack.pb.h"
#include "pb_encode.h"

#ifndef UNIT_TEST
#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"
#endif

#include <stdarg.h>
#include <stdint.h>
#include <string.h>

STATIC_ASSERT (Log_size <= 255U, "a Log record must fit one frame's 255-byte payload");
STATIC_ASSERT (LOGGER_LEVEL_ERROR == LogLevel_LEVEL_ERROR && LOGGER_LEVEL_WARN == LogLevel_LEVEL_WARN &&
               LOGGER_LEVEL_INFO == LogLevel_LEVEL_INFO && LOGGER_LEVEL_DEBUG == LogLevel_LEVEL_DEBUG &&
               LOGGER_LEVEL_DATA == LogLevel_LEVEL_DATA,
               "logger.h's levels must match LogLevel in flapjack.proto");

#define PRIMARY_LOGGER_IS_ME() (HAL_GetCurrentCPUID () == CFG_PRIMARY_LOGGER)
#define MAX_NSINKS             4U
#define LOG_TRUNCATED_MARK     '~'

// NOLINTBEGIN
static SHARED_MEM_BSS_SECTION LoggerWriteToSink_t gLoggerSinks[MAX_NSINKS] = { 0 };
static SHARED_MEM_BSS_SECTION uint8_t gCurrentSinkIdx                      = 0U;
/* The other core's records on their way to the primary, each a length byte then the record. */
static SHARED_MEM_BSS_SECTION uint8_t gForwardRingStorage[1024]            = { 0 };
static SHARED_MEM_BSS_SECTION RingBuff g_ForwardRing                       = { 0 };
static SHARED_MEM_BSS_SECTION bool gLoggerInitialized                      = false;
// NOLINTEND

/*
 * This core's record as it is built, and its encoding behind a length byte.
 * Static rather than on the stack of whichever task logs, which would cost
 * every task ~450 B; the lock keeps two tasks out of them at once.
 */
static Log s_record;
static uint8_t s_encoded[1U + Log_size];
static uint32_t s_textLen;

#ifndef UNIT_TEST
static StaticSemaphore_t s_lockStorage;
static SemaphoreHandle_t s_lock;
#endif

/*
 * Returns false when the line has to be dropped: from an interrupt, where a
 * task can hold the lock. Before the scheduler starts, or while it is
 * suspended, nothing can preempt, so no lock is needed. A mutex rather than a
 * critical section, because formatting takes tens of microseconds, and masking
 * the data-ready interrupts that long would shift their timestamps.
 */
static bool Logger_Lock (bool* pTaken) {

    *pTaken = false;
#ifndef UNIT_TEST
    if (xPortIsInsideInterrupt () != pdFALSE) {
        return false;
    }
    if (s_lock != NULL && xTaskGetSchedulerState () == taskSCHEDULER_RUNNING) {
        (void)xSemaphoreTake (s_lock, portMAX_DELAY);
        *pTaken = true;
    }
#endif
    return true;
}

static void Logger_Unlock (bool taken) {
#ifndef UNIT_TEST
    if (taken) {
        (void)xSemaphoreGive (s_lock);
    }
#else
    FJ_UNUSED (taken);
#endif
}

static void Logger_WriteToSinks (uint8_t const* pRecord, uint32_t len) {

    for (uint32_t i = 0; i < gCurrentSinkIdx; ++i) {
        if (gLoggerSinks[i] != NULL) {
            gLoggerSinks[i](pRecord, len);
        }
    }
}

/*
 * The primary drains the other core's records, from gcstx through
 * SyncProcessTasks. A record whose last bytes have not landed yet waits for
 * the next notification.
 */
static eSTATUS_t LoggerSyncUARTTaskHandler (DefaultTask const* pTask) {

    FJ_UNUSED (pTask);
    if (PRIMARY_LOGGER_IS_ME () == false) {
        return eSTATUS_SUCCESS;
    }

    bool taken;
    if (!Logger_Lock (&taken)) {
        return eSTATUS_FAILURE;
    }
    uint8_t len = 0U;
    while (RingBuffPeek (&g_ForwardRing, 0U, &len, 1U) == 1U && RingBuffGetFull (&g_ForwardRing) >= 1U + (size_t)len) {
        (void)RingBuffRead (&g_ForwardRing, s_encoded, 1U + (size_t)len);
        Logger_WriteToSinks (&s_encoded[1], len);
    }
    Logger_Unlock (taken);
    return eSTATUS_SUCCESS;
}

static void Logger_PutChar (void* p, char ch) {

    FJ_UNUSED (p);
    if (s_textLen + 1U < sizeof (s_record.text)) {
        s_record.text[s_textLen++] = ch;
    } else {
        s_record.text[sizeof (s_record.text) - 2U] = LOG_TRUNCATED_MARK;
    }
}

void Logger_Log (uint32_t level, char const* pFunction, uint32_t line, char const* fmt, ...) {

    bool taken;
    if (!Logger_Lock (&taken)) {
        return;
    }

    s_textLen = 0U;
    va_list va;
    va_start (va, fmt);
    tfp_format (NULL, Logger_PutChar, fmt, va);
    va_end (va);
    s_record.text[s_textLen] = '\0';

    s_record.uptime_ms = GetMilliseconds ();
    s_record.level     = (LogLevel)level;
    s_record.core      = (HAL_GetCurrentCPUID () == CM7_CPUID) ? 7U : 4U;
    s_record.line      = line;
    (void)strncpy (s_record.function, pFunction, sizeof (s_record.function) - 1U);
    s_record.function[sizeof (s_record.function) - 1U] = '\0';

    pb_ostream_t os = pb_ostream_from_buffer (&s_encoded[1], Log_size);
    if (pb_encode (&os, Log_fields, &s_record)) {
        s_encoded[0] = (uint8_t)os.bytes_written;
        if (PRIMARY_LOGGER_IS_ME ()) {
            Logger_WriteToSinks (&s_encoded[1], os.bytes_written);
        } else if (RingBuffGetFree (&g_ForwardRing) >= 1U + os.bytes_written) {
            // One write, so the primary never sees a length without its record.
            (void)RingBuffWrite (&g_ForwardRing, s_encoded, 1U + os.bytes_written);
            (void)SyncNotifyTaskUartOut ((uint16_t)RingBuffGetFull (&g_ForwardRing));
        }
    }
    Logger_Unlock (taken);
}

eSTATUS_t LoggerAddSink (LoggerWriteToSink_t sink) {

    if (!sink || gCurrentSinkIdx >= MAX_NSINKS) {
        return eSTATUS_FAILURE;
    }
    gLoggerSinks[gCurrentSinkIdx++] = sink;
    return eSTATUS_SUCCESS;
}

eSTATUS_t LoggerRemoveSink (LoggerWriteToSink_t fpSink) {

    if (!fpSink || !gCurrentSinkIdx) {
        return eSTATUS_FAILURE;
    }
    for (uint8_t i = 0; i < gCurrentSinkIdx; ++i) {
        if (gLoggerSinks[i] == fpSink) {

            gLoggerSinks[i] = NULL;
            // Shift remaining sinks down
            for (uint8_t j = i; j < gCurrentSinkIdx - 1; ++j) {
                gLoggerSinks[j] = gLoggerSinks[j + 1];
            }
            --gCurrentSinkIdx;
            return eSTATUS_SUCCESS;
        }
    }
    return eSTATUS_FAILURE;
}

eSTATUS_t LoggerInit (void) {

#ifndef UNIT_TEST
    s_lock = xSemaphoreCreateMutexStatic (&s_lockStorage);
#endif
    // Both cores register this task handler, but only the primary logger
    // core actually writes to the sinks
    if (SyncRegisterHandler (eSYNC_TASKID_UART_OUT, LoggerSyncUARTTaskHandler) != eSTATUS_SUCCESS) {
        return eSTATUS_FAILURE;
    }

    __disable_irq ();
    Platform_LockTake ();

    if (gLoggerInitialized) {
        goto end;
    }

    gCurrentSinkIdx = 0U;
    memset ((void*)gLoggerSinks, 0, sizeof (gLoggerSinks));

    if (RingBuffInit (gForwardRingStorage, sizeof (gForwardRingStorage), &g_ForwardRing)) {
        gLoggerInitialized = true;
    }
end:
    Platform_LockRelease ();
    __enable_irq ();
    return eSTATUS_SUCCESS;
}
