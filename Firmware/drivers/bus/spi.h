#ifndef PERIPHS_SPI_H
#define PERIPHS_SPI_H

#include "core/core.h"
#include "hal.h"
#include "target.h"

#include "drivers/device.h"
#include "drivers/io/gpio.h"

#include <stdint.h>
#include <string.h>

#define SPI_MAX_DEVICES_PER_BUS 3U

typedef struct {
    SPI_TypeDef* pInstance;
    GPIO_TypeDef* pSck;
    GPIO_TypeDef* pMiso;
    GPIO_TypeDef* pMosi;
    uint32_t sckPin;
    uint32_t misoPin;
    uint32_t mosiPin;
    uint32_t af;
    uint64_t kernelClock; /* RCC_PERIPHCLK_SPIx, for HAL_RCCEx_GetPeriphCLKFreq */
    uint32_t maxSckHz;    /* 0 = uncapped, uses a fixed /64 */
} SpiHardware_t;

typedef struct {
    eBUS_ID_t id;
    SPI_HandleTypeDef handle;
    SpiHardware_t hardware;
    /* Serialises whole chip-select assertions. It is opaque here on purpose. It
     * is a FreeRTOS mutex, and spi.c is the only file that needs to know that. */
    void* lock;
} SpiBus_t;

typedef struct {
    SpiBus_t* pBus;
    SerialDeviceDesc_t desc; // a copy, so the caller's need not outlive the device
} SpiDev_t;

typedef struct {
    uint8_t const* pTxData;
    uint8_t* pRxData;
    uint32_t size;
} SpiDevTransaction_t;

FJ_DECLARE_SHARED (SpiBus_t, g_SpiBuses[]);
FJ_DECLARE_SHARED (uint32_t, g_NumSpiBuses);

SpiBus_t* Spi_GetBusById (eBUS_ID_t busId);
eSTATUS_t Spi_InitSystem (void);
eSTATUS_t SpiDev_Init (SerialDeviceDesc_t const* pDesc, SpiDev_t* pOutDev);
eSTATUS_t SpiDev_Write (SpiDev_t* pDev, uint8_t const* pData, uint16_t size);
eSTATUS_t SpiDev_WriteRegister (SpiDev_t* pDev, uint8_t reg, uint8_t const* pData, uint16_t size);
eSTATUS_t SpiDev_ReadRegister (SpiDev_t* pDev, uint8_t reg, uint8_t* pOutData, uint16_t size);
eSTATUS_t SpiDev_WriteRead (SpiDev_t* pDev, uint8_t const* pTxData, uint8_t* pRxData, uint16_t size);
eSTATUS_t SpiDev_Transactions (SpiDev_t* pDev, SpiDevTransaction_t* pTransactions, uint32_t nTransactions);

#endif /* PERIPHS_SPI_H */