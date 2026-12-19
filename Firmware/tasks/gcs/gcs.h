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
 * Every byte on the wire is a frame, [0xAA][0x55][id][len][protobuf][crc]:
 *
 *   logger      -> Gcs_SendLog()    TX, id 7, one Log record per LOG_* call
 *   sim link    -> Gcs_SendFrame()  TX, ids 3-4 (main.c hands it the function)
 *   telemetry.c -> Gcs_SendFrame()  TX, ids 16-24
 *   commands    <- command.c        RX, id 6, decoded in the RX task
 *
 * No TX waits for a UART. On each link, every frame is copied whole into one
 * 2.5 KB ring, in order, and the TC interrupt sends them, so nothing can split
 * a frame. A frame waits behind whatever is queued ahead of it: at 460800 baud
 * a full ring is 56 ms, though log lines are rare once booted. A full ring
 * drops the newest frame whole, and Gcs_GetDroppedBytes() counts it. A link
 * that cannot keep up (a radio holding CTS) drops its own copy; the others
 * carry on.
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
#define GCS_MSG_LOG      7U
#define GCS_MSG_ATTITUDE 16U
#define GCS_MSG_POSITION 17U
#define GCS_MSG_GPS_FIX  18U
#define GCS_MSG_BARO     19U
#define GCS_MSG_ORIGIN   20U
#define GCS_MSG_STATUS   21U
#define GCS_MSG_POWER    22U
#define GCS_MSG_HEALTH   23U
#define GCS_MSG_HEARTBEAT 24U

/* Larger than every message on the wire but the Log records, which take their
 * own path (Gcs_SendLog): Heartbeat (148 bytes at most) is the largest. main.c
 * and telemetry.c static-assert that the sim link's and the telemetry messages
 * fit, so the next field that outgrows this fails the build instead of breaking
 * every frame.
 *
 * The wire format does not care: the length field is one byte, so anything up
 * to 255 frames correctly. The cost is memory: the deframers' payloads plus two
 * stack buffers in gcs.c, and one more on the stack of any task that sends a
 * frame. */
#define GCS_MAX_PAYLOAD  160U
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
// whole (their rings were full) rather than corrupting the stream.
eSTATUS_t Gcs_SendFrame (uint8_t msgId, uint8_t const* pPayload, uint8_t len);

// Frame one encoded Log record as id 7 and queue it on every link.
// Best effort: a link without room drops it whole and counts it. The logger's
// sink: it holds the logger's lock across the call, which is what makes this
// function's static frame buffer safe, so nothing else may call it, and it must
// never log.
void Gcs_SendLog (uint8_t const* pRecord, uint32_t len);

// Bytes dropped for want of TX space, text and frames, summed over the links.
// Non-zero means a link is saturated; lower CFG_LOG_LEVEL or raise the baud.
uint32_t Gcs_GetDroppedBytes (void);

#endif // TASKS_GCS_GCS_H
