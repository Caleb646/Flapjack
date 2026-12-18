#ifndef TASKS_GCS_GCS_H
#define TASKS_GCS_GCS_H

/*
 * Sole owner of the board's gcs links: GCS_UART everywhere, and GCS_TELEM_UART
 * where the board has one (V4's J3). Every byte in or out of those UARTs
 * passes through here. This is the only module that calls UartPort_Init or
 * UartPort_Write on them. Every byte goes out on every link, and a command is
 * accepted from any of them.
 *
 * Three streams share each wire:
 *
 *   logger   -> Gcs_SendText()   TX, raw ASCII
 *   sim link -> Gcs_SendFrame()  TX, ids 3-5 (main.c hands it the function)
 *   commands <- command.c        RX, id 6, decoded in the RX task
 *
 * Two streams, one wire:
 *
 *   <{"type":"debug",...}>\r\n     log text, passes through untouched
 *   [0xAA][0x55][id][len][pb][crc] framed binary
 *
 * They are unambiguous because log text is 7-bit ASCII and the frame magic is
 * 0xAA, so a text byte can never open a frame. Everything depends on that, so
 * NEVER put a non-ASCII byte through SendText. The payoff is that a plain terminal still
 * shows readable logs and the host needs no unwrapping for them.
 *
 * Neither kind of TX waits for a UART. On each link, frames are copied into the
 * port's 512-byte priority ring and text into its 2 KB bulk ring, and the TC
 * interrupt sends them, emptying the frame ring first. A frame is copied in
 * whole, so text can never split it, and it waits behind at most the 16 text
 * bytes already in the FIFO. So a log flood can never corrupt or meaningfully
 * delay an actuator command. It loses log lines instead, and
 * Gcs_GetDroppedBytes() counts them. A link that cannot keep up (a radio
 * holding CTS) drops its own copy; the others carry on.
 */

#include "core/core.h"

#include <stdbool.h>
#include <stdint.h>

/*
 * Frame message id registry. Every client shares this one namespace.
 * 1-5 belong to the sim link (SIM_MSG_* in drivers/sim_link/sim_link.h).
 */
#define GCS_MSG_COMMAND 6U

/* Larger than every message on the wire. Telemetry is the largest, at
 * Telemetry_size (msgs/proto/sim.pb.h). main.c static-asserts that the sim
 * link's payload fits, so the next field that outgrows this fails the build
 * instead of breaking every frame.
 *
 * The wire format does not care: the length field is one byte, so anything up
 * to 255 frames correctly. The cost is memory: one static s_rxPayload plus two
 * stack buffers in gcs.c. So each 32 bytes here is 32 of .bss and 32
 * more on the stack of any task that sends a frame. Every one of those tasks had
 * at least 700 bytes of measured headroom (see main.c) at 128, so 160 is
 * affordable rather than merely convenient. */
#define GCS_MAX_PAYLOAD  160U
#define GCS_MAX_FRAME    (5U + GCS_MAX_PAYLOAD)

// One-time init: claims the UART, creates the rings/stream, registers the
// logger sink. Call once from main.c before the scheduler starts.
eSTATUS_t Gcs_Init (void);

// Blocking pumps. Each returns after one unit of work, so the caller is a bare
// for(;;) loop - see gcs_task.c, where the task bodies live.
void Gcs_RxUpdate (void);
void Gcs_TxUpdate (void);

// Queue a framed message on every link and return at once. All-or-nothing per
// link: a frame is never partially queued. FAILURE means every link dropped it
// whole (their frame rings were full) rather than corrupting the stream.
eSTATUS_t Gcs_SendFrame (uint8_t msgId, uint8_t const* pPayload, uint8_t len);

// Queue raw ASCII (log text). Best effort: a write that does not fit is dropped
// whole and counted. Task context only, matching the logger's existing contract.
void Gcs_SendText (uint8_t const* pData, uint32_t len);

// Bytes dropped for want of TX space, text and frames, summed over the links.
// Non-zero means a link is saturated; lower CFG_LOG_LEVEL or raise the baud.
uint32_t Gcs_GetDroppedBytes (void);

#endif // TASKS_GCS_GCS_H
