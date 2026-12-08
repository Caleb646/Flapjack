#ifndef DRIVERS_SERIAL_SERIAL_LINK_H
#define DRIVERS_SERIAL_SERIAL_LINK_H

/*
 * Sole owner of the SERIAL_LINK UART. Every byte in or out of that peripheral
 * passes through here. This is the only module that calls UartPort_Init or
 * UartPort_Write on it.
 *
 * Three consumers share the wire:
 *
 *   logger  -> SerialLink_SendText()   TX, raw ASCII
 *   simlink -> SerialLink_SendFrame()  TX, ids 3-5
 *   shell   -> RegisterHandler()       RX, id 6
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
 * TX is split by what can afford to wait. Frames are written synchronously by
 * their producer, so actuator timing is unchanged by this module. Only log
 * text is buffered, and the TX task drains it in bounded chunks. A mutex stops
 * the two from interleaving mid-frame. So a log flood can never corrupt or
 * meaningfully delay an actuator command. It loses log lines instead, and
 * SerialLink_GetDroppedBytes() counts them.
 */

#include "core/core.h"

#include <stdbool.h>
#include <stdint.h>

/*
 * Frame message id registry. Every client shares this one namespace.
 * 1-5 belong to the sim link (SIM_MSG_* in drivers/sim_link/sim_link.h).
 */
#define SERIAL_MSG_SHELL_CMD     6U
#define SERIAL_LINK_MAX_MSG_ID   8U

/* Larger than every message on the wire. Telemetry is the largest, at
 * Telemetry_size (msgs/proto/sim.pb.h). sim_link.c static-asserts
 * the fit, so the next field that outgrows this fails the build instead of
 * breaking every frame.
 *
 * The wire format does not care: the length field is one byte, so anything up
 * to 255 frames correctly. The cost is memory: one static s_rxPayload plus two
 * stack buffers in serial_link.c. So each 32 bytes here is 32 of .bss and 32
 * more on the stack of any task that sends a frame. Every one of those tasks had
 * at least 700 bytes of measured headroom (see main.c) at 128, so 160 is
 * affordable rather than merely convenient. */
#define SERIAL_LINK_MAX_PAYLOAD  160U
#define SERIAL_LINK_MAX_FRAME    (5U + SERIAL_LINK_MAX_PAYLOAD)

typedef void (*SerialLink_Handler_t) (uint8_t const* pPayload, uint8_t len);

// One-time init: claims the UART, creates the rings/stream, registers the
// logger sink. Call once from main.c before the scheduler starts.
eSTATUS_t SerialLink_Init (void);

// Blocking pumps. Each returns after one unit of work, so the caller is a bare
// for(;;) loop - see tasks/serial_link/, where the task bodies live.
void SerialLink_RxUpdate (void);
void SerialLink_TxUpdate (void);

// Route inbound frames carrying msgId to handler. Called from RxTask context.
eSTATUS_t SerialLink_RegisterHandler (uint8_t msgId, SerialLink_Handler_t handler);

// Write a framed message synchronously: blocks until the UART has sent it.
// All-or-nothing: a frame is never partially written, so FAILURE means it was
// dropped whole rather than corrupting the stream.
eSTATUS_t SerialLink_SendFrame (uint8_t msgId, uint8_t const* pPayload, uint8_t len);

// Queue raw ASCII (log text). Best effort: any excess is dropped and counted.
// Task context only, matching the logger's existing contract.
void SerialLink_SendText (uint8_t const* pData, uint32_t len);

// Log bytes dropped for want of TX space. Non-zero means the link is saturated;
// lower CFG_LOG_LEVEL or raise the baud.
uint32_t SerialLink_GetDroppedBytes (void);

#endif // DRIVERS_SERIAL_SERIAL_LINK_H
