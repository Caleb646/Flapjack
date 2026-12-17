#include "drivers/power/ina226.h"

#include "target.h"

#include "core/core.h"

#include "drivers/bus/i2c.h"

#include <stdint.h>

#if defined(BATT_I2C_BUS_ID)

#define INA226_I2C_ADDRESS      0x40U

#define INA226_REG_CONFIG       0x00U
#define INA226_REG_BUS_VOLTAGE  0x02U
#define INA226_REG_CURRENT      0x04U
#define INA226_REG_CALIBRATION  0x05U
#define INA226_REG_MASK_ENABLE  0x06U
#define INA226_REG_ALERT_LIMIT  0x07U
#define INA226_REG_MANUF_ID     0xFEU
#define INA226_REG_DIE_ID       0xFFU

#define INA226_MANUF_ID_TI      0x5449U
#define INA226_DIE_ID_DEVICE    0x2260U // top 12 bits; the low 4 are the die revision

#define INA226_CONFIG_RESET     0x8000U
/* Bit 14 is reserved and reads 1. AVG 4, VBUSCT and VSHCT 1.1 ms, shunt and bus
 * continuous: a fresh pair every 4 x 2.2 = 8.8 ms. */
#define INA226_CONFIG           0x4327U

/* CAL = 0.00512 / (current LSB x shunt) = 0.00512 / (5 mA x 0.5 mOhm). The
 * part forgets it with +3V3, so it is written on every init. */
#define INA226_CALIBRATION      0x0800U
#define INA226_CURRENT_LSB_A    0.005F
#define INA226_BUS_LSB_V        0.00125F

#define INA226_MASK_BUL         (1U << 12U) // ALERT on bus under-voltage; APOL (bit 1) 0 = active low
#define INA226_MASK_CVRF        (1U << 3U)  // conversion ready; cleared by reading this register

/* 5.5 V in bus LSBs. Below it the power board is not supplying the servo and
 * motor rails (plan.md, the USB-only interlock). */
#define INA226_BUS_UNDER_LIMIT  0x1130U

static I2cDev_t s_Dev;

static eSTATUS_t Ina226_WriteReg (uint8_t reg, uint16_t value) {

    uint8_t const tx[2] = { (uint8_t)(value >> 8U), (uint8_t)value }; // registers are big-endian
    return I2cDev_WriteRegister (&s_Dev, reg, tx, sizeof (tx));
}

static eSTATUS_t Ina226_ReadReg (uint8_t reg, uint16_t* pOut) {

    uint8_t rx[2]    = { 0 };
    eSTATUS_t status = I2cDev_ReadRegister (&s_Dev, reg, rx, sizeof (rx));
    *pOut            = (uint16_t)(((uint16_t)rx[0] << 8U) | rx[1]);
    return status;
}

eSTATUS_t Ina226_Init (void) {

    static SerialDeviceDesc_t const desc = {
        .name  = "ina226",
        .busId = BATT_I2C_BUS_ID,
        .i2c   = { .address = INA226_I2C_ADDRESS },
    };
    RETURN_IF (STATUS_FAIL (I2cDev_Init (&desc, &s_Dev)), eSTATUS_FAILURE, "INA226: no I2C bus");

    uint16_t manufId = 0U;
    uint16_t dieId   = 0U;
    RETURN_IF (STATUS_FAIL (Ina226_ReadReg (INA226_REG_MANUF_ID, &manufId)), eSTATUS_BUS_ERROR, "INA226: no answer");
    RETURN_IF (STATUS_FAIL (Ina226_ReadReg (INA226_REG_DIE_ID, &dieId)), eSTATUS_BUS_ERROR, "INA226: no answer");
    if ((manufId != INA226_MANUF_ID_TI) || ((dieId & 0xFFF0U) != INA226_DIE_ID_DEVICE)) {
        LOG_ERROR ("INA226: unexpected ID 0x%04X/0x%04X", manufId, dieId);
        return eSTATUS_DEV_ERROR;
    }

    static struct {
        uint8_t reg;
        uint16_t value;
    } const writes[] = {
        { INA226_REG_CONFIG, INA226_CONFIG_RESET }, // the MCU can reset without the part
        { INA226_REG_CONFIG, INA226_CONFIG },
        { INA226_REG_CALIBRATION, INA226_CALIBRATION },
        { INA226_REG_ALERT_LIMIT, INA226_BUS_UNDER_LIMIT },
        { INA226_REG_MASK_ENABLE, INA226_MASK_BUL },
    };
    for (uint32_t i = 0; i < ARRAY_SIZE (writes); ++i) {
        RETURN_IF (STATUS_FAIL (Ina226_WriteReg (writes[i].reg, writes[i].value)), eSTATUS_BUS_ERROR,
                   "INA226: configuration failed");
    }

    LOG_INFO ("INA226 initialized");
    return eSTATUS_SUCCESS;
}

eSTATUS_t Ina226_Read (Ina226Data_t* pOutData) {

    if (!pOutData || !s_Dev.pBus) {
        return eSTATUS_NULL_ARG;
    }

    uint16_t mask = 0U;
    eSTATUS_t status = Ina226_ReadReg (INA226_REG_MASK_ENABLE, &mask);
    if (STATUS_FAIL (status)) {
        return status;
    }
    if ((mask & INA226_MASK_CVRF) == 0U) {
        return eSTATUS_BUSY;
    }

    uint16_t bus     = 0U;
    uint16_t current = 0U;
    status           = Ina226_ReadReg (INA226_REG_BUS_VOLTAGE, &bus);
    if (STATUS_OK (status)) {
        status = Ina226_ReadReg (INA226_REG_CURRENT, &current);
    }
    if (STATUS_FAIL (status)) {
        return status;
    }

    pOutData->busVolts    = (float)bus * INA226_BUS_LSB_V;
    pOutData->currentAmps = (float)(int16_t)current * INA226_CURRENT_LSB_A * BATT_CURRENT_TRIM;
    return eSTATUS_SUCCESS;
}

#else // board has no battery monitor

eSTATUS_t Ina226_Init (void) {

    return eSTATUS_UNSUPPORTED;
}

eSTATUS_t Ina226_Read (Ina226Data_t* pOutData) {

    FJ_UNUSED (pOutData);
    return eSTATUS_UNSUPPORTED;
}

#endif // BATT_I2C_BUS_ID
