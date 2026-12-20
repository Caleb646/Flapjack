#ifndef DRIVERS_USB_USB_H
#define DRIVERS_USB_USB_H

/*
 * The USB CDC serial port: OTG FS, on the pins the board header names
 * (USB_DM_* / USB_DP_*), one CDC interface at full speed, through TinyUSB
 * (Vendor/tinyusb). The port looks like a UartPort_t: two transmit rings the
 * caller provides, all-or-nothing writes, frames first.
 *
 * TinyUSB runs the core in slave mode: the OTG interrupt moves 64-byte packets,
 * and everything else runs in Usb_Update, which one task calls in a loop. That
 * task refills TinyUSB's CDC buffer from the rings and delivers received bytes.
 * A write wakes it the way a UART write sets TCIE: it pends the OTG interrupt,
 * which hands the refill to the task, so a write never waits.
 *
 * VBUS sensing is off and the B-session is forced valid (TinyUSB's default),
 * because the board's VBUS divider may sit below the core's threshold.
 */

#include "core/core.h"
#include "common/ring_buff.h"

#include <stdbool.h>
#include <stdint.h>

// From the USB task, not an ISR. ctx is the port's cfg.rxCtx.
typedef void (*UsbRxCallback_t) (void* ctx, uint8_t const* pData, uint32_t len);

typedef struct {
    UsbRxCallback_t rxCallback;
    void* rxCtx;
    RingBuff txPriority;
    RingBuff txBulk;
    volatile bool txRequested;
} Usb_t;

typedef struct UsbPort_s {
    Usb_t* pUsb;
    struct {
        UsbRxCallback_t rxCallback;
        void* rxCtx;
        uint8_t irqPriority;   // numerically at or above configMAX_SYSCALL_INTERRUPT_PRIORITY
        // Transmit ring storage, owned by the caller, as for UartPort_t.
        uint8_t* pTxBuf;
        uint32_t txSize;
        uint8_t* pTxPriorityBuf;
        uint32_t txPrioritySize;
    } cfg;
} UsbPort_t;

// Pins, clocks and rings; the stack does not run until Usb_Start. Before the
// scheduler is fine. FAILURE on a board with no USB_ENABLED.
eSTATUS_t UsbPort_Init (UsbPort_t* pOutPort);

/*
 * Queue bytes and return at once. All or nothing: FAILURE means none of it was
 * queued, because the ring has no room. While no host has the port open (DTR
 * clear) the bytes are discarded and the write succeeds, as a UART's would with
 * nothing on the line. Two tasks writing must hold a lock the caller provides.
 */
eSTATUS_t UsbPort_Write (UsbPort_t* pPort, uint8_t const* pData, uint32_t size);

/* Room in the bulk ring, as UartPort_TxFree: under the writers' lock, the
 * writes that follow fit. UINT32_MAX while no host has the port open, because
 * every write is then discarded and succeeds. */
uint32_t UsbPort_TxFree (UsbPort_t* pPort);
// The same, on the ring the refill empties first.
eSTATUS_t UsbPort_WritePriority (UsbPort_t* pPort, uint8_t const* pData, uint32_t size);

// Starts TinyUSB. From the task that calls Usb_Update, after UsbPort_Init.
eSTATUS_t Usb_Start (void);

// Runs the stack. Blocks until it has work.
void Usb_Update (void);

#endif // DRIVERS_USB_USB_H
