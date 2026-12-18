#include "devices/power.h"

#include "hal.h"
#include "target.h"

#include "drivers/io/exti.h"
#include "drivers/io/gpio.h"
#include "drivers/power/ina226.h"

#include <string.h>

/* The power board supplies the servo and motor rails only from the battery, so
 * a bus voltage above this means a battery is connected. Below 2S empty. */
#define POWER_BATTERY_MIN_V      5.5F
/* Consecutive good reads to change state. Appearing is quick; going away is
 * slower, so one low read under a load transient cannot take it away. */
#define POWER_APPEAR_READS       3U
#define POWER_LOSS_READS         10U
#define POWER_INIT_RETRY_MS      1000U

struct PowerMonitor_s {
    eSTATUS_t (*Init) (SerialDeviceDesc_t const* pDev);
    eSTATUS_t (*Read) (Ina226Data_t* pOutData);
    SerialDeviceDesc_t dev;
    float currentTrim; // shunt tolerance correction, measured on the bench
};

/* The board's battery monitor, if it declares one. Empty on a board without:
 * then nothing is measured and the battery always counts as present. */
static PowerMonitor_t const s_Monitors[] = {
#if defined(INA226_I2C_BUS_ID)
    {
        .Init        = Ina226_Init,
        .Read        = Ina226_Read,
        .dev         = { .name = "ina226", .busId = INA226_I2C_BUS_ID, .i2c = { .address = INA226_I2C_ADDRESS } },
        .currentTrim = INA226_CURRENT_TRIM,
    },
#endif
};

/* A variable rather than ARRAY_SIZE: on a board with no monitor the list is
 * empty, and a literal 0 in a comparison trips -Wtype-limits. */
static uint32_t const s_MonitorCount = ARRAY_SIZE (s_Monitors);

typedef struct {
    GPIO_TypeDef* pPort; // NULL: the board has no EXT_FAULT line
    uint16_t pin;
} PowerPin_t;

/* TPS2553 /FAULT for +5V_EXT: open drain, active low, with its own pull-up. */
static PowerPin_t const s_ExtFault = {
#if defined(EXT_FAULT_GPIO_PORT)
    .pPort = EXT_FAULT_GPIO_PORT,
    .pin   = EXT_FAULT_GPIO_PIN,
#endif
};

/* Set by the EXTI on either edge, cleared by Power_Update. The TPS2553 holds
 * /FAULT low only while it is limiting, so a short overload can begin and end
 * between two polls; the latch keeps it. */
static bool volatile s_ExtFaultLatched;

static void Power_ExtFaultEdge (void* ctx) {

    FJ_UNUSED (ctx);
    s_ExtFaultLatched = true;
}

static bool Power_ExtFaultActive (void) {

    bool const latched = s_ExtFaultLatched;
    s_ExtFaultLatched  = false;
    return latched || (HAL_GPIO_ReadPin (s_ExtFault.pPort, s_ExtFault.pin) == GPIO_PIN_RESET);
}

static void Power_ExtFaultInit (void) {

    ExtiConf_t const conf = {
        .pPort       = s_ExtFault.pPort,
        .pin         = s_ExtFault.pin,
        .trigger     = GPIO_MODE_IT_RISING_FALLING,
        .pull        = GPIO_NOPULL,
        .irqPriority = 6U, // calls no RTOS API, so any priority will do
        .callback    = Power_ExtFaultEdge,
        .ctx         = NULL,
    };
    if (STATUS_FAIL (Exti_Register (&conf))) {
        LOG_ERROR ("EXT_FAULT: failed to claim its EXTI line; polled only");
        GPIO_ENABLE_CLOCK (s_ExtFault.pPort);
        GPIO_InitTypeDef init = { .Pin = s_ExtFault.pin, .Mode = GPIO_MODE_INPUT, .Pull = GPIO_NOPULL };
        HAL_GPIO_Init (s_ExtFault.pPort, &init);
    }
}

void Power_Init (Power_t* pOutPower) {

    memset (pOutPower, 0, sizeof (Power_t));

    pOutPower->pMonitor  = (s_MonitorCount > 0U) ? s_Monitors : NULL; // one per board
    pOutPower->monitored = pOutPower->pMonitor != NULL;
    pOutPower->present   = !pOutPower->monitored;
    if (pOutPower->monitored) {
        pOutPower->monitorUp     = STATUS_OK (pOutPower->pMonitor->Init (&pOutPower->pMonitor->dev));
        pOutPower->msLastInitTry = GetMilliseconds ();
    }

    if (s_ExtFault.pPort != NULL) {
        Power_ExtFaultInit ();
    }
}

void Power_Update (Power_t* pPower) {

    if (s_ExtFault.pPort != NULL) {
        pPower->ext5vFault = Power_ExtFaultActive ();
    }

    if (!pPower->monitored) {
        return;
    }

    /* An INA226 that never answered leaves the battery absent, which keeps
     * the actuators undriven: the safe side. Keep trying, in case it was a
     * bus glitch at boot. */
    if (!pPower->monitorUp) {
        if ((GetMilliseconds () - pPower->msLastInitTry) >= POWER_INIT_RETRY_MS) {
            pPower->msLastInitTry = GetMilliseconds ();
            pPower->monitorUp     = STATUS_OK (pPower->pMonitor->Init (&pPower->pMonitor->dev));
        }
        return;
    }

    /* BUSY (no conversion since the last read) and bus errors change nothing:
     * neither says anything about the battery. */
    Ina226Data_t data = { 0 };
    if (STATUS_FAIL (pPower->pMonitor->Read (&data))) {
        return;
    }
    pPower->busVolts    = data.busVolts;
    pPower->currentAmps = data.currentAmps * pPower->pMonitor->currentTrim;

    if (data.busVolts > POWER_BATTERY_MIN_V) {
        pPower->belowCount = 0U;
        if (!pPower->present && (++pPower->aboveCount >= POWER_APPEAR_READS)) {
            pPower->present = true;
        }
    } else {
        pPower->aboveCount = 0U;
        if (pPower->present && (++pPower->belowCount >= POWER_LOSS_READS)) {
            pPower->present = false;
        }
    }
}
