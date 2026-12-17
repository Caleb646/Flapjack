#ifndef DRIVERS_IO_LED_H
#define DRIVERS_IO_LED_H

/*
 * Board LEDs, by schematic net name. LED_CM7 and LED_CM4 kept their V3 names
 * so the board files did not change; on the single-core V4 they mean nothing
 * about cores. An LED the board does not declare ignores every call.
 */

#include <stdbool.h>

typedef enum {
    eLED_CM7 = 0,
    eLED_CM4,
    eLED_FAULT,
    eLED_COUNT
} eLed_t;

void Led_Init (void); // every declared LED off
void Led_Set (eLed_t led, bool on);
void Led_Toggle (eLed_t led);

#endif // DRIVERS_IO_LED_H
