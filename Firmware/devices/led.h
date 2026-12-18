#ifndef DEVICES_LED_H
#define DEVICES_LED_H

/*
 * The board's status LEDs, by colour. Which ones a board has comes from
 * LED_<COLOUR>_GPIO_PORT / _PIN in its board header; an LED the board does not
 * declare ignores every call. What each colour means belongs to whoever drives
 * it (tasks/heartbeat/heartbeat.c), not to this layer.
 */

#include <stdbool.h>

typedef enum {
    eLED_GREEN = 0,
    eLED_BLUE,
    eLED_RED,
    eLED_COUNT
} eLed_t;

void Led_Init (void); // every declared LED off
void Led_Set (eLed_t led, bool on);

#endif // DEVICES_LED_H
