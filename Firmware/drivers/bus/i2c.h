#ifndef DRIVERS_BUS_I2C_H
#define DRIVERS_BUS_I2C_H

#include "core/core.h"
#include "hal.h"
#include "target.h"

#include "drivers/device.h"

#include <stdint.h>

typedef struct {
    I2C_TypeDef* pInstance;
    GPIO_TypeDef* pScl;
    GPIO_TypeDef* pSda;
    uint32_t sclPin;
    uint32_t sdaPin;
    uint32_t af;
} I2cHardware_t;

typedef struct {
    eBUS_ID_t id;
    I2C_HandleTypeDef handle;
    I2cHardware_t hardware;
    /* Serialises whole register transfers, for the reason given on SpiBus_t. */
    void* lock;
} I2cBus_t;

typedef struct {
    I2cBus_t* pBus;
    SerialDeviceDesc_t desc; // a copy, so the caller's need not outlive the device
} I2cDev_t;

eSTATUS_t I2c_InitSystem (void);
eSTATUS_t I2cDev_Init (SerialDeviceDesc_t const* pDesc, I2cDev_t* pOutDev);
eSTATUS_t I2cDev_WriteRegister (I2cDev_t* pDev, uint8_t reg, uint8_t const* pData, uint16_t size);
eSTATUS_t I2cDev_ReadRegister (I2cDev_t* pDev, uint8_t reg, uint8_t* pOutData, uint16_t size);

#endif /* DRIVERS_BUS_I2C_H */
