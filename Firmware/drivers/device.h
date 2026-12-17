#ifndef DRIVERS_DEVICE_H
#define DRIVERS_DEVICE_H

/*
 * Types shared by every sensor driver interface, independent of which part is
 * fitted or which bus it sits on.
 *
 * DataReadySignal_t is how a driver tells whoever is waiting that a new sample
 * is available. A driver receives it in its driver struct's cfg and only ever
 * calls Notify, from ISR context. What sits on the other side (a task
 * notification, a semaphore, or nothing at all) is up to the caller, so no
 * driver has to include FreeRTOS to wake a task.
 *
 * The signal is not tied to EXTI. For the IMU, mag and baro the source is a
 * data-ready pin (drivers/io/exti.h), but the GPS raises the same signal from
 * its UART ISR when a sentence completes. One signal type serves several
 * sources.
 *
 * A NULL Notify means the caller is not using interrupts, and the driver must
 * leave the part's interrupt output alone. Read() polls the data registers
 * either way: the signal decides WHEN a read happens, not where the data comes
 * from. So a driver whose caller passes nothing keeps working unchanged.
 *
 * irqPriority travels with the signal because its constraint belongs to
 * Notify, not to the pin. An ISR that calls a FreeRTOS `...FromISR` API must
 * run at a priority numerically >= configMAX_SYSCALL_INTERRUPT_PRIORITY. The
 * layer that supplies Notify is the one that knows this, and it is the only
 * layer that can static-assert it.
 */

#include "hal.h"

#include "core/ids.h"

#include <stdint.h>

typedef void (*DataReadyFn_t) (void* ctx);

typedef struct {
    DataReadyFn_t Notify;   // Called in ISR context. NULL means the caller polls; leave the part's INT alone.
    void* ctx;
    uint8_t irqPriority;
} DataReadySignal_t;

/*
 * One device on a serial bus: what to call it and how it is wired. Which union
 * member applies follows from busId's range (BUS_ID_IS_SPI / _I2C / _UART in
 * core/ids.h), so there is no separate bus-type field to disagree with it.
 *
 * Board headers describe each fitted part with <PART>_* macros, and the device
 * layer (devices/<class>.c) builds these from them. A backend gets one and
 * reads its wiring from nothing else, which is what lets a board carry two
 * parts of one class, or two of one part.
 */
typedef struct {
    char const* name; // in logs, including the bus layer's own errors
    eBUS_ID_t busId;
    union {
        struct {
            GPIO_TypeDef* pNssPort;
            uint16_t nssPin;
        } spi;
        struct {
            uint8_t address; // 7-bit, unshifted
        } i2c;
        struct {
            uint32_t baud;
        } uart;
    };
    GPIO_TypeDef* pDrdyPort; // NULL: no data-ready line, so the caller polls
    uint16_t drdyPin;
} SerialDeviceDesc_t;

#endif // DRIVERS_DEVICE_H
