#ifndef TASKS_GCS_GCS_H
#define TASKS_GCS_GCS_H

/*
 * Sole owner of the board's gcs links: GCS_UART everywhere, GCS_TELEM_UART where
 * the board has one (V4's J3), and the USB CDC port where it has GCS_USB (V4).
 * Every byte in or out of those passes through here. This is the only module
 * that calls UartPort_Init or UartPort_Write on those UARTs, or uses
 * drivers/usb. Every byte goes out on every link, and a command is accepted
 * from any of them.
 *
 * Three streams share each wire:
 *
 *   logger   -> Gcs_SendText()   TX, raw ASCII
 *   sim link -> Gcs_SendFrame()  TX, ids 3-4 (main.c hands it the function)
 *   telemetry.c -> Gcs_SendFrame()  TX, ids 16-23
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
 * 16-23 are the telemetry messages in flapjack.proto, in its order.
 */
#define GCS_MSG_COMMAND  6U
#define GCS_MSG_ATTITUDE 16U
#define GCS_MSG_POSITION 17U
#define GCS_MSG_GPS_FIX  18U
#define GCS_MSG_BARO     19U
#define GCS_MSG_ORIGIN   20U
#define GCS_MSG_STATUS   21U
#define GCS_MSG_POWER    22U
#define GCS_MSG_HEALTH   23U

/* Larger than every message on the wire: Attitude (41 bytes) is the largest.
 * main.c and telemetry.c static-assert that the sim link's and the telemetry
 * messages fit, so the next field that outgrows this fails the build instead of
 * breaking every frame.
 *
 * The wire format does not care: the length field is one byte, so anything up
 * to 255 frames correctly. The cost is memory: the deframers' payloads plus two
 * stack buffers in gcs.c, and one more on the stack of any task that sends a
 * frame. */
#define GCS_MAX_PAYLOAD  64U
#define GCS_MAX_FRAME    (5U + GCS_MAX_PAYLOAD)

// One-time init: claims the UART, creates the rings/stream, registers the
// logger sink. Call once from main.c before the scheduler starts.
eSTATUS_t Gcs_Init (void);

// Blocking pumps. Each returns after one unit of work, so the caller is a bare
// for(;;) loop - see gcs_task.c, where the task bodies live. Gcs_TxUpdate
// returns after a log line or timeoutTicks, whichever comes first.
void Gcs_RxUpdate (void);
void Gcs_TxUpdate (uint32_t timeoutTicks);

// The USB link (boards with GCS_USB): starts TinyUSB, then runs it. Both from
// the USB task; Gcs_UsbUpdate blocks until the stack has work.
eSTATUS_t Gcs_UsbStart (void);
void Gcs_UsbUpdate (void);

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
