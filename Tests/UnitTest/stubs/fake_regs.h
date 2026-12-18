#ifndef TESTS_STUBS_FAKE_REGS_H
#define TESTS_STUBS_FAKE_REGS_H
/*
 * A register-level stand-in for drivers/bus/i2c.c and spi.c, and the EXTI
 * data-ready calls, so a sensor driver runs on the host against register
 * contents a test chooses. Both buses share it: a test drives one driver.
 *
 * A read of N bytes starting at `reg` returns the first N bytes of
 * g_FakeRegs[reg], so a burst is set up at its start register, the way the
 * part's address auto-increment presents it. Every write is recorded in order.
 */
#include "core/core.h"

#include <stdint.h>

#define FAKE_REG_BYTES   8U
#define FAKE_MAX_WRITES  32U

typedef struct {
    uint8_t reg;
    uint8_t data[FAKE_REG_BYTES];
    uint16_t size;
} FakeWrite_t;

extern uint8_t g_FakeRegs[256][FAKE_REG_BYTES];
extern FakeWrite_t g_FakeWrites[FAKE_MAX_WRITES];
extern uint32_t g_FakeWriteCount;

void FakeRegs_Reset (void);

/* The index of the last write to `reg`, or -1 if there was none. */
int32_t FakeRegs_LastWrite (uint8_t reg);

/* The value of write `index`: its one byte, or two bytes read big-endian. */
uint32_t FakeRegs_WriteValue (int32_t index);

#endif // TESTS_STUBS_FAKE_REGS_H
