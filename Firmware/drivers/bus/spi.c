#include "hal.h"
#include "target.h"

#include "core/core.h"

#include "drivers/bus/spi.h"

#include "drivers/io/gpio.h"

#include "FreeRTOS.h"
#include "semphr.h"

#include <stdint.h>
#include <string.h>

/* A board caps each bus at the rated SCK of the slowest part on it. A bus left
 * uncapped keeps the fixed /64 prescaler that every bus used before (see
 * Spi_Prescaler). */
#ifndef SPI_1_MAX_SCK_HZ
#define SPI_1_MAX_SCK_HZ 0U
#endif
#ifndef SPI_2_MAX_SCK_HZ
#define SPI_2_MAX_SCK_HZ 0U
#endif
#ifndef SPI_3_MAX_SCK_HZ
#define SPI_3_MAX_SCK_HZ 0U
#endif
#ifndef SPI_4_MAX_SCK_HZ
#define SPI_4_MAX_SCK_HZ 0U
#endif
#ifndef SPI_5_MAX_SCK_HZ
#define SPI_5_MAX_SCK_HZ 0U
#endif

#define SPI_CREATE(INSTANCE, SPI_NAME, KERNEL_CLOCK)               \
    {                                                              \
        .id = e##SPI_NAME##_BUS_ID, .handle = { 0 }, .hardware = { \
            .pInstance   = (INSTANCE),                             \
            .pSck        = SPI_NAME##_SCK_GPIO_PORT,               \
            .pMiso       = SPI_NAME##_MISO_GPIO_PORT,              \
            .pMosi       = SPI_NAME##_MOSI_GPIO_PORT,              \
            .sckPin      = SPI_NAME##_SCK_GPIO_PIN,                \
            .misoPin     = SPI_NAME##_MISO_GPIO_PIN,               \
            .mosiPin     = SPI_NAME##_MOSI_GPIO_PIN,               \
            .af          = SPI_NAME##_AF,                          \
            .kernelClock = (KERNEL_CLOCK),                         \
            .maxSckHz    = SPI_NAME##_MAX_SCK_HZ                   \
        }                                                          \
    }

FJ_DEFINE_SHARED (SpiBus_t, g_SpiBuses[]) = {
#if BRD_IS_ENABLED(SPI_1)
    SPI_CREATE (SPI1, SPI_1, RCC_PERIPHCLK_SPI1),
#endif
#if BRD_IS_ENABLED(SPI_2)
    SPI_CREATE (SPI2, SPI_2, RCC_PERIPHCLK_SPI2),
#endif
#if BRD_IS_ENABLED(SPI_3)
    SPI_CREATE (SPI3, SPI_3, RCC_PERIPHCLK_SPI3),
#endif
#if BRD_IS_ENABLED(SPI_4)
    SPI_CREATE (SPI4, SPI_4, RCC_PERIPHCLK_SPI4),
#endif
#if BRD_IS_ENABLED(SPI_5)
    SPI_CREATE (SPI5, SPI_5, RCC_PERIPHCLK_SPI5),
#endif
};

FJ_DEFINE_SHARED (uint32_t, g_NumSpiBuses) = sizeof (g_SpiBuses) / sizeof (g_SpiBuses[0]);

/* Static rather than xSemaphoreCreateMutex(), because this build uses heap_1,
 * which never reclaims an allocation, and every other long-lived object here is
 * already static. */
static StaticSemaphore_t s_BusLockBuffers[sizeof (g_SpiBuses) / sizeof (g_SpiBuses[0])];

/*
 * One lock per bus, held across a whole chip-select assertion.
 *
 * SPI5 carries the magnetometer and the barometer on separate chip selects, and
 * their tasks are independent. Without this lock, a task preempted between
 * dropping its NSS and raising it again leaves BOTH parts selected, and the two
 * transactions interleave on the wire. Polling hid the problem, because the
 * tasks woke on the same tick and each finished within it. Any change that
 * decouples them from the tick makes it routine.
 *
 * The corruption is nearly invisible from higher layers. Nothing checks a
 * mangled magnetometer read. It goes into Madgwick, comes out as attitude, and
 * reaches the altitude estimate as hundreds of metres of error.
 */
static inline void SpiBus_Lock (SpiDev_t* pDev) {

    (void)xSemaphoreTake ((SemaphoreHandle_t)pDev->pBus->lock, portMAX_DELAY);
}

static inline void SpiBus_Unlock (SpiDev_t* pDev) {

    (void)xSemaphoreGive ((SemaphoreHandle_t)pDev->pBus->lock);
}

void Spi_IrqHandler (eBUS_ID_t busId) {
    SpiBus_t* pBus = Spi_GetBusById (busId);
    if (pBus) {
        HAL_SPI_IRQHandler (&pBus->handle);
    }
}

#define SPI_DEF_IRQ_HANDLER(BUS_ID)              \
    void SPI##BUS_ID##_IRQHandler (void) {       \
        Spi_IrqHandler (eSPI_##BUS_ID##_BUS_ID); \
    }

#if BRD_IS_ENABLED(SPI_1)
SPI_DEF_IRQ_HANDLER (1)
#endif
#if BRD_IS_ENABLED(SPI_2)
SPI_DEF_IRQ_HANDLER (2)
#endif
#if BRD_IS_ENABLED(SPI_3)
SPI_DEF_IRQ_HANDLER (3)
#endif
#if BRD_IS_ENABLED(SPI_4)
SPI_DEF_IRQ_HANDLER (4)
#endif
#if BRD_IS_ENABLED(SPI_5)
SPI_DEF_IRQ_HANDLER (5)
#endif

/*
 * Returns the fastest prescaler that keeps SCK at or under the bus's cap,
 * worked out from the kernel clock the RCC actually feeds the bus. That clock
 * is not SYSCLK. SPI1-3 run from pll1_q and SPI4/5 from HSI
 * (PeriphClock_Config in platform.c), and pll1_q changes whenever the clock
 * tree does.
 */
static uint32_t Spi_Prescaler (SpiBus_t const* pBus) {

    static uint32_t const prescalers[] = {
        SPI_BAUDRATEPRESCALER_2,  SPI_BAUDRATEPRESCALER_4,  SPI_BAUDRATEPRESCALER_8,
        SPI_BAUDRATEPRESCALER_16, SPI_BAUDRATEPRESCALER_32, SPI_BAUDRATEPRESCALER_64,
        SPI_BAUDRATEPRESCALER_128,
    };

    if (pBus->hardware.maxSckHz == 0U) {
        return SPI_BAUDRATEPRESCALER_64;
    }

    uint32_t const kernelHz = HAL_RCCEx_GetPeriphCLKFreq (pBus->hardware.kernelClock);
    for (uint32_t i = 0; i < ARRAY_SIZE (prescalers); ++i) {
        if ((kernelHz >> (i + 1U)) <= pBus->hardware.maxSckHz) {
            return prescalers[i];
        }
    }
    return SPI_BAUDRATEPRESCALER_256;
}

eSTATUS_t Spi_InitSystem (void) {

    /* Kernel clock sources are selected in Platform_Init. */
    __HAL_RCC_SPI1_CLK_ENABLE ();
    __HAL_RCC_SPI2_CLK_ENABLE ();
    __HAL_RCC_SPI3_CLK_ENABLE ();
    __HAL_RCC_SPI4_CLK_ENABLE ();
    __HAL_RCC_SPI5_CLK_ENABLE ();

    for (uint32_t i = 0; i < g_NumSpiBuses; ++i) {

        GPIO_ENABLE_CLOCK (g_SpiBuses[i].hardware.pSck);
        GPIO_ENABLE_CLOCK (g_SpiBuses[i].hardware.pMiso);
        GPIO_ENABLE_CLOCK (g_SpiBuses[i].hardware.pMosi);

        GPIO_InitTypeDef gpioInit = { 0 };
        gpioInit.Mode             = GPIO_MODE_AF_PP;
        gpioInit.Pull             = GPIO_NOPULL;
        gpioInit.Speed            = GPIO_SPEED_FREQ_VERY_HIGH;
        gpioInit.Alternate        = g_SpiBuses[i].hardware.af;

        gpioInit.Pin = g_SpiBuses[i].hardware.sckPin;
        HAL_GPIO_Init (g_SpiBuses[i].hardware.pSck, &gpioInit);

        gpioInit.Pin = g_SpiBuses[i].hardware.misoPin;
        HAL_GPIO_Init (g_SpiBuses[i].hardware.pMiso, &gpioInit);

        gpioInit.Pin = g_SpiBuses[i].hardware.mosiPin;
        HAL_GPIO_Init (g_SpiBuses[i].hardware.pMosi, &gpioInit);

        SPI_HandleTypeDef* pHandle = &g_SpiBuses[i].handle;
        pHandle->Instance          = g_SpiBuses[i].hardware.pInstance;
        pHandle->Init.Mode         = SPI_MODE_MASTER;
        pHandle->Init.Direction    = SPI_DIRECTION_2LINES;
        pHandle->Init.DataSize     = SPI_DATASIZE_8BIT;
        pHandle->Init.CLKPolarity  = SPI_POLARITY_LOW;
        pHandle->Init.CLKPhase     = SPI_PHASE_1EDGE;
        // Manage NSS manually
        pHandle->Init.NSS               = SPI_NSS_SOFT;
        pHandle->Init.BaudRatePrescaler = Spi_Prescaler (&g_SpiBuses[i]);
        pHandle->Init.FirstBit          = SPI_FIRSTBIT_MSB;
        pHandle->Init.TIMode            = SPI_TIMODE_DISABLE;
        pHandle->Init.CRCCalculation    = SPI_CRCCALCULATION_DISABLE;
        pHandle->Init.CRCPolynomial     = 0x0;
        // Manage NSS manually
        pHandle->Init.NSSPMode                   = SPI_NSS_PULSE_DISABLE;
        pHandle->Init.NSSPolarity                = SPI_NSS_POLARITY_LOW;
        pHandle->Init.FifoThreshold              = SPI_FIFO_THRESHOLD_01DATA;
        pHandle->Init.TxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
        pHandle->Init.RxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
        pHandle->Init.MasterSSIdleness           = SPI_MASTER_SS_IDLENESS_00CYCLE;
        pHandle->Init.MasterInterDataIdleness    = SPI_MASTER_INTERDATA_IDLENESS_00CYCLE;
        pHandle->Init.MasterReceiverAutoSusp     = SPI_MASTER_RX_AUTOSUSP_DISABLE;
        pHandle->Init.MasterKeepIOState          = SPI_MASTER_KEEP_IO_STATE_DISABLE;
        pHandle->Init.IOSwap                     = SPI_IO_SWAP_DISABLE;
        if (HAL_SPI_Init (pHandle) != HAL_OK) {
            return eSTATUS_FAILURE;
        }
    }

    for (uint32_t i = 0; i < g_NumSpiBuses; ++i) {
        g_SpiBuses[i].lock = xSemaphoreCreateMutexStatic (&s_BusLockBuffers[i]);
        if (!g_SpiBuses[i].lock) {
            return eSTATUS_FAILURE;
        }
    }

    /*
     * Creating a FreeRTOS object enters a critical section, and this port starts
     * uxCriticalNesting at 0xaaaaaaaa. Only xPortStartScheduler() sets it to
     * zero. So before the scheduler runs, entering the critical section masks
     * interrupts through BASEPRI, and the matching exit never brings the count
     * down to zero to unmask them. That stops the TIM16 tick and hangs the
     * HAL_Delay(10) in Core_Init(). We unmask by hand here, which is exactly
     * what vTaskStartScheduler() does when it starts the first task. Any
     * function that runs before the scheduler and creates a FreeRTOS object
     * must make the same call before it returns.
     */
    portENABLE_INTERRUPTS ();

    return eSTATUS_SUCCESS;
}

SpiBus_t* Spi_GetBusById (eBUS_ID_t busId) {

    for (uint32_t i = 0; i < g_NumSpiBuses; ++i) {
        if (g_SpiBuses[i].id == busId) {
            return &g_SpiBuses[i];
        }
    }
    return NULL;
}

eSTATUS_t SpiDev_Init (SerialDeviceDesc_t const* pDesc, SpiDev_t* pOutDev) {

    if (!pDesc || !pOutDev) {
        return eSTATUS_FAILURE;
    }

    SpiBus_t* pBus = BUS_ID_IS_SPI (pDesc->busId) ? Spi_GetBusById (pDesc->busId) : NULL;
    if (!pBus) {
        LOG_ERROR ("%s: not on an enabled SPI bus", pDesc->name);
        return eSTATUS_FAILURE;
    }

    GPIO_TypeDef* pNssPort    = pDesc->spi.pNssPort;
    uint16_t nssPin           = pDesc->spi.nssPin;
    GPIO_InitTypeDef gpioInit = { 0 };
    gpioInit.Mode             = GPIO_MODE_OUTPUT_PP;
    gpioInit.Pull             = GPIO_NOPULL;
    gpioInit.Speed            = GPIO_SPEED_FREQ_VERY_HIGH;
    gpioInit.Pin              = nssPin;
    GPIO_ENABLE_CLOCK (pNssPort);
    HAL_GPIO_Init (pNssPort, &gpioInit);
    HAL_GPIO_WritePin (pNssPort, nssPin, GPIO_PIN_SET);

    pOutDev->desc = *pDesc;
    pOutDev->pBus = pBus;
    return eSTATUS_SUCCESS;
}

eSTATUS_t SpiDev_WriteRead_ (SpiDev_t* pDev, uint8_t const* pTx, uint8_t* pRx, uint32_t size) {

    if (!pDev || !pDev->pBus || !pDev->pBus->hardware.pInstance) {
        return eSTATUS_FAILURE;
    }

    SPI_TypeDef* pInstance = pDev->pBus->hardware.pInstance;

    LL_SPI_SetTransferSize (pInstance, size);
    LL_SPI_Enable (pInstance);
    LL_SPI_StartMasterTransfer (pInstance);
    while (size) {

        while (!LL_SPI_IsActiveFlag_TXP (pInstance)) {
        }

        uint8_t b = pTx ? *(pTx++) : 0xFF;
        LL_SPI_TransmitData8 (pInstance, b);

        while (!LL_SPI_IsActiveFlag_RXP (pInstance)) {
        }

        b = LL_SPI_ReceiveData8 (pInstance);
        if (pRx) {
            *(pRx++) = b;
        }
        --size;
    }
    while (!LL_SPI_IsActiveFlag_EOT (pInstance)) {
    }
    LL_SPI_ClearFlag_TXTF (pInstance);
    LL_SPI_Disable (pInstance);
    return eSTATUS_SUCCESS;
}

eSTATUS_t SpiDev_Write (SpiDev_t* pDev, uint8_t const* pData, uint16_t size) {

    SpiBus_Lock (pDev);
    HAL_GPIO_WritePin (pDev->desc.spi.pNssPort, pDev->desc.spi.nssPin, GPIO_PIN_RESET);
    HAL_StatusTypeDef status = HAL_SPI_Transmit (&pDev->pBus->handle, pData, size, HAL_MAX_DELAY);
    HAL_GPIO_WritePin (pDev->desc.spi.pNssPort, pDev->desc.spi.nssPin, GPIO_PIN_SET);
    SpiBus_Unlock (pDev);

    return (status == HAL_OK) ? eSTATUS_SUCCESS : eSTATUS_FAILURE;
}

eSTATUS_t SpiDev_WriteRegister (SpiDev_t* pDev, uint8_t reg, uint8_t const* pData, uint16_t size) {

    SpiBus_Lock (pDev);
    HAL_GPIO_WritePin (pDev->desc.spi.pNssPort, pDev->desc.spi.nssPin, GPIO_PIN_RESET);
    reg &= 0x7FU; // clear read bit
    HAL_StatusTypeDef status  = HAL_SPI_Transmit (&pDev->pBus->handle, &reg, 1U, HAL_MAX_DELAY);
    HAL_StatusTypeDef status2 = HAL_SPI_Transmit (&pDev->pBus->handle, pData, size, HAL_MAX_DELAY);
    HAL_GPIO_WritePin (pDev->desc.spi.pNssPort, pDev->desc.spi.nssPin, GPIO_PIN_SET);
    SpiBus_Unlock (pDev);

    return (status == HAL_OK && status2 == HAL_OK) ? eSTATUS_SUCCESS : eSTATUS_FAILURE;
}

eSTATUS_t SpiDev_ReadRegister (SpiDev_t* pDev, uint8_t reg, uint8_t* pOutData, uint16_t size) {

    SpiBus_Lock (pDev);
    HAL_GPIO_WritePin (pDev->desc.spi.pNssPort, pDev->desc.spi.nssPin, GPIO_PIN_RESET);
    reg |= 0x80U; // set read bit
    HAL_StatusTypeDef status = HAL_SPI_Transmit (&pDev->pBus->handle, &reg, 1U, HAL_MAX_DELAY);

    /*
     * Use full duplex rather than HAL_SPI_Receive, which sets CFG2.COMM to
     * simplex receiver (SPI_2LINES_RX). Renode's STM32H7_SPI leaves COMM as an
     * unimplemented tag and only clocks the slave on a TXDR write, so the
     * simplex path hangs forever under the SIL. With HAL_MAX_DELAY, the timeout
     * never fires either. Sending pOutData back out is harmless, because every
     * part on these buses ignores MOSI once the address byte has been sent.
     */
    HAL_StatusTypeDef status2 =
    HAL_SPI_TransmitReceive (&pDev->pBus->handle, pOutData, pOutData, size, HAL_MAX_DELAY);
    HAL_GPIO_WritePin (pDev->desc.spi.pNssPort, pDev->desc.spi.nssPin, GPIO_PIN_SET);
    SpiBus_Unlock (pDev);

    return (status == HAL_OK && status2 == HAL_OK) ? eSTATUS_SUCCESS : eSTATUS_FAILURE;
}

eSTATUS_t SpiDev_WriteRead (SpiDev_t* pDev, uint8_t const* pTxData, uint8_t* pRxData, uint16_t size) {

    SpiBus_Lock (pDev);
    HAL_GPIO_WritePin (pDev->desc.spi.pNssPort, pDev->desc.spi.nssPin, GPIO_PIN_RESET);
    HAL_StatusTypeDef status =
    HAL_SPI_TransmitReceive (&pDev->pBus->handle, pTxData, pRxData, size, HAL_MAX_DELAY);
    HAL_GPIO_WritePin (pDev->desc.spi.pNssPort, pDev->desc.spi.nssPin, GPIO_PIN_SET);
    SpiBus_Unlock (pDev);
    return (status == HAL_OK) ? eSTATUS_SUCCESS : eSTATUS_FAILURE;
}

eSTATUS_t SpiDev_Transactions (SpiDev_t* pDev, SpiDevTransaction_t* pTransactions, uint32_t nTransactions) {

    SpiBus_Lock (pDev);
    HAL_GPIO_WritePin (pDev->desc.spi.pNssPort, pDev->desc.spi.nssPin, GPIO_PIN_RESET);
    for (uint32_t i = 0; i < nTransactions; ++i) {
        SpiDevTransaction_t* pTransaction = &pTransactions[i];
        HAL_SPI_TransmitReceive (
        &pDev->pBus->handle,
        pTransaction->pTxData,
        pTransaction->pRxData,
        pTransaction->size,
        HAL_MAX_DELAY
        );
    }
    HAL_GPIO_WritePin (pDev->desc.spi.pNssPort, pDev->desc.spi.nssPin, GPIO_PIN_SET);
    SpiBus_Unlock (pDev);
    return eSTATUS_SUCCESS;
}
