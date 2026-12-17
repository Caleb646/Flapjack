#include "drivers/io/led.h"

#include "hal.h"
#include "target.h"

#include "drivers/io/gpio.h"

#include <stddef.h>
#include <stdint.h>

typedef struct {
    GPIO_TypeDef* pPort;
    uint16_t pin;
} LedPin_t;

// Active high: each pin drives its LED's anode through a resistor.
static LedPin_t const s_Leds[eLED_COUNT] = {
#if BRD_IS_ENABLED(LED_CM7)
    [eLED_CM7] = { LED_CM7_GPIO_PORT, LED_CM7_GPIO_PIN },
#endif
#if BRD_IS_ENABLED(LED_CM4)
    [eLED_CM4] = { LED_CM4_GPIO_PORT, LED_CM4_GPIO_PIN },
#endif
#if BRD_IS_ENABLED(LED_FAULT)
    [eLED_FAULT] = { LED_FAULT_GPIO_PORT, LED_FAULT_GPIO_PIN },
#endif
};

void Led_Init (void) {

    for (uint32_t i = 0; i < (uint32_t)eLED_COUNT; ++i) {
        if (s_Leds[i].pPort == NULL) {
            continue;
        }
        GPIO_ENABLE_CLOCK (s_Leds[i].pPort);
        HAL_GPIO_WritePin (s_Leds[i].pPort, s_Leds[i].pin, GPIO_PIN_RESET);
        GPIO_InitTypeDef gpioInit = { 0 };
        gpioInit.Pin              = s_Leds[i].pin;
        gpioInit.Mode             = GPIO_MODE_OUTPUT_PP;
        gpioInit.Pull             = GPIO_NOPULL;
        gpioInit.Speed            = GPIO_SPEED_FREQ_LOW;
        HAL_GPIO_Init (s_Leds[i].pPort, &gpioInit);
    }
}

void Led_Set (eLed_t led, bool on) {

    if ((led < eLED_COUNT) && (s_Leds[led].pPort != NULL)) {
        if (on) {
            GPIO_SetHigh (s_Leds[led].pPort, s_Leds[led].pin);
        } else {
            GPIO_SetLow (s_Leds[led].pPort, s_Leds[led].pin);
        }
    }
}

void Led_Toggle (eLed_t led) {

    if ((led < eLED_COUNT) && (s_Leds[led].pPort != NULL)) {
        HAL_GPIO_TogglePin (s_Leds[led].pPort, s_Leds[led].pin);
    }
}
