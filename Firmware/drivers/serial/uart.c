#include "hal.h"
#include "target.h"

#include "core/core.h"

#include "drivers/io/gpio.h"

#include "drivers/serial/uart.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

/* Both FIFOs are 16 deep. TC means the TX FIFO and the shift register are empty,
 * so this many bytes always fit then. */
#define UART_FIFO_DEPTH 16U

#define UART_HARDWARE(TYPE, UART_NUM)           \
    .pInstance = UART_##UART_NUM##_INSTANCE,     \
    .pRx       = UART_##UART_NUM##_RX_GPIO_PORT, \
    .pTx       = UART_##UART_NUM##_TX_GPIO_PORT, \
    .rxPin     = UART_##UART_NUM##_RX_GPIO_PIN,  \
    .txPin     = UART_##UART_NUM##_TX_GPIO_PIN,  \
    .af        = UART_##UART_NUM##_AF,           \
    .irqId     = TYPE##UART_NUM##_IRQn

#define UART_CREATE(TYPE, UART_NUM) \
    { .id = UART_##UART_NUM##_ID, .hardware = { UART_HARDWARE (TYPE, UART_NUM) } }

#define UART_CREATE_FLOW_CONTROL(TYPE, UART_NUM)        \
    {                                                   \
        .id       = UART_##UART_NUM##_ID,               \
        .hardware = {                                   \
            UART_HARDWARE (TYPE, UART_NUM),             \
            .pCts   = UART_##UART_NUM##_CTS_GPIO_PORT,  \
            .pRts   = UART_##UART_NUM##_RTS_GPIO_PORT,  \
            .ctsPin = UART_##UART_NUM##_CTS_GPIO_PIN,   \
            .rtsPin = UART_##UART_NUM##_RTS_GPIO_PIN,   \
        },                                              \
    }

FJ_DEFINE_SHARED (Uart_t, g_Uarts[]) = {
#if BRD_IS_ENABLED(UART_1)
    UART_CREATE (USART, 1),
#endif
#if BRD_IS_ENABLED(UART_2)
    UART_CREATE (USART, 2),
#endif
#if BRD_IS_ENABLED(UART_3)
    UART_CREATE (USART, 3),
#endif
#if BRD_IS_ENABLED(UART_4)
    UART_CREATE (UART, 4),
#endif
#if BRD_IS_ENABLED(UART_5)
    UART_CREATE (UART, 5),
#endif
#if BRD_IS_ENABLED(UART_6) && defined(UART_6_CTS_GPIO_PORT)
    UART_CREATE_FLOW_CONTROL (USART, 6),
#elif BRD_IS_ENABLED(UART_6)
    UART_CREATE (USART, 6),
#endif
};
FJ_DEFINE_SHARED (uint32_t, g_NumUarts) = sizeof (g_Uarts) / sizeof (g_Uarts[0]);

/*
 * Refill the TX FIFO from the rings, or turn TCIE off once they are empty.
 * Counting to 16 rather than polling TXFNF, because Renode has no FIFO and its
 * TXFNF bit is an always-set TXE. Each TDR write clears TC, so on the board this
 * runs once per 16 bytes. Renode sends a byte the moment it is written and sets
 * TC again, so there the loop in the caller empties the rings in one go.
 */
static uint32_t Uart_TakeTx (Uart_t* pUart, uint8_t* pOut, uint32_t max) {
    uint32_t n = (uint32_t)RingBuffRead (&pUart->txPriority, pOut, max);
    return n + (uint32_t)RingBuffRead (&pUart->txBulk, &pOut[n], max - n);
}

static void Uart_RefillTx (Uart_t* pUart) {

    USART_TypeDef* pInstance = pUart->hardware.pInstance;
    uint8_t bytes[UART_FIFO_DEPTH];
    uint32_t n = Uart_TakeTx (pUart, bytes, UART_FIFO_DEPTH);
    if (n == 0U) {
        CLEAR_BIT (pInstance->CR1, USART_CR1_TCIE);
        return;
    }
    for (uint32_t i = 0; i < n; ++i) {
        pInstance->TDR = bytes[i];
    }
}

/* With TCIE off the ISR no longer reads the rings, so this is their only reader. */
static void Uart_FlushPolled (Uart_t* pUart) {

    USART_TypeDef* pInstance = pUart->hardware.pInstance;
    CLEAR_BIT (pInstance->CR1, USART_CR1_TCIE);
    uint8_t byte;
    while (Uart_TakeTx (pUart, &byte, 1U) == 1U) {
        /* On the board TXFNF, FIFO not full; in Renode the same bit is TXE. */
        while ((pInstance->ISR & USART_ISR_TXE_TXFNF) == 0U) {
        }
        pInstance->TDR = byte;
    }
    while ((pInstance->ISR & USART_ISR_TC) == 0U) {
    }
}

/* A ring that was never given storage is invalid, and RingBuffGetFree reads 0. */
static void Uart_InitTxRing (RingBuff* pRing, uint8_t* pBuf, uint32_t size) {
    if (!RingBuffInit (pBuf, size, pRing)) {
        memset (pRing, 0, sizeof (*pRing));
    }
}

static eSTATUS_t UartPort_Queue (UartPort_t* pPort, RingBuff* pRing, uint8_t const* pData, uint32_t size) {

    /* All or nothing. The ISR only ever frees space, so what fits now still fits. */
    if (!pData || size == 0U || RingBuffGetFree (pRing) < size) {
        return eSTATUS_FAILURE;
    }
    (void)RingBuffWrite (pRing, pData, size);
    /* TC is set while the line is idle, so this interrupts at once. If the ISR
     * ran just before the write and turned TCIE off, this turns it back on. */
    SET_BIT (pPort->pUart->hardware.pInstance->CR1, USART_CR1_TCIE);
    return eSTATUS_SUCCESS;
}

void Uart_IrqHandler (uart_id_t id) {

    Uart_t* pUart = Uart_GetById (id);
    if (pUart) {
        USART_TypeDef* pInstance = pUart->hardware.pInstance;
        /* Before HAL_UART_IRQHandler, which would see TCIE and TC both set and
         * end a HAL transmit that does not exist by turning TCIE off. */
        while ((pInstance->CR1 & USART_CR1_TCIE) && (pInstance->ISR & USART_ISR_TC)) {
            Uart_RefillTx (pUart);
        }
        /* A while, not an if, because the RX FIFO can hold several bytes. */
        while (__HAL_UART_GET_FLAG (&pUart->handle, UART_FLAG_RXNE) != RESET && pUart->rxCallback) {
            uint8_t data = (uint8_t)(pInstance->RDR);
            pUart->rxCallback (pUart->rxCtx, &data, 1U);
        }
        /*
         * HAL treats an overrun as a blocking error: HAL_UART_IRQHandler clears
         * RXNEIE and nothing re-enables it, so one late byte used to silence the
         * port until reboot. On the RC link, that was a lost link that never
         * recovered. Clearing the flag first keeps HAL off that path, and the
         * dropped byte costs one frame its CRC. RDR was just read, so another overrun needs two more
         * byte-times, far longer than HAL takes to sample the flags.
         */
        if (pUart->rxCallback && __HAL_UART_GET_FLAG (&pUart->handle, UART_FLAG_ORE) != RESET) {
            __HAL_UART_CLEAR_FLAG (&pUart->handle, UART_CLEAR_OREF);
        }
        HAL_UART_IRQHandler (&pUart->handle);
    }
}

#define UART_DEF_ISR(TYPE, UART_NUM)            \
    void TYPE##UART_NUM##_IRQHandler (void) {   \
        Uart_IrqHandler (UART_##UART_NUM##_ID); \
    }

#if BRD_IS_ENABLED(UART_1)
UART_DEF_ISR (USART, 1)
#endif
#if BRD_IS_ENABLED(UART_2)
UART_DEF_ISR (USART, 2)
#endif
#if BRD_IS_ENABLED(UART_3)
UART_DEF_ISR (USART, 3)
#endif
#if BRD_IS_ENABLED(UART_4)
UART_DEF_ISR (UART, 4)
#endif
#if BRD_IS_ENABLED(UART_5)
UART_DEF_ISR (UART, 5)
#endif
#if BRD_IS_ENABLED(UART_6)
UART_DEF_ISR (USART, 6)
#endif

eSTATUS_t Uart_InitSystem (void) {

    /* Kernel clock sources are selected in Platform_Init. */
    __HAL_RCC_USART1_CLK_ENABLE ();
    __HAL_RCC_USART2_CLK_ENABLE ();
    __HAL_RCC_USART3_CLK_ENABLE ();
    __HAL_RCC_UART4_CLK_ENABLE ();
    __HAL_RCC_UART5_CLK_ENABLE ();
    __HAL_RCC_USART6_CLK_ENABLE ();


    // HAL_NVIC_SetPriority (USART1_IRQn, 5, 0);
    // HAL_NVIC_EnableIRQ (USART1_IRQn);
    // __HAL_UART_ENABLE_IT (&g_Uarts[0].handle, UART_IT_ERR);
    // __HAL_UART_ENABLE_IT (&g_Uarts[0].handle, UART_IT_NE);
    //__HAL_UART_ENABLE_IT (&g_Uarts[0]->handle, UART_IT_);


    for (uint32_t i = 0; i < g_NumUarts; ++i) {

        Uart_t* pUart               = &g_Uarts[i];
        UartHardware_t* pHardware   = &pUart->hardware;
        UART_HandleTypeDef* pHandle = &pUart->handle;

        GPIO_ENABLE_CLOCK (pHardware->pRx);
        GPIO_ENABLE_CLOCK (pHardware->pTx);

        GPIO_InitTypeDef gpioInit = {
            .Mode      = GPIO_MODE_AF_PP,
            .Pull      = GPIO_NOPULL,
            .Speed     = GPIO_SPEED_FREQ_VERY_HIGH,
            .Alternate = pHardware->af,
        };

        gpioInit.Pin = pHardware->rxPin;
        HAL_GPIO_Init (pHardware->pRx, &gpioInit);

        gpioInit.Pin = pHardware->txPin;
        HAL_GPIO_Init (pHardware->pTx, &gpioInit);

        bool const flowControl = (pHardware->pCts != NULL);
        if (flowControl) {
            GPIO_ENABLE_CLOCK (pHardware->pCts);
            GPIO_ENABLE_CLOCK (pHardware->pRts);
            gpioInit.Pin = pHardware->ctsPin;
            HAL_GPIO_Init (pHardware->pCts, &gpioInit);
            gpioInit.Pin = pHardware->rtsPin;
            HAL_GPIO_Init (pHardware->pRts, &gpioInit);
        }

        pHandle->Instance                    = pHardware->pInstance;
        pHandle->Init.BaudRate               = 115200U;
        pHandle->Init.WordLength             = UART_WORDLENGTH_8B;
        pHandle->Init.StopBits               = UART_STOPBITS_1;
        pHandle->Init.Parity                 = UART_PARITY_NONE;
        pHandle->Init.Mode                   = UART_MODE_TX_RX;
        pHandle->Init.HwFlowCtl              = flowControl ? UART_HWCONTROL_RTS_CTS : UART_HWCONTROL_NONE;
        pHandle->Init.OverSampling           = UART_OVERSAMPLING_16;
        pHandle->Init.OneBitSampling         = UART_ONE_BIT_SAMPLE_DISABLE;
        pHandle->Init.ClockPrescaler         = UART_PRESCALER_DIV1;
        pHandle->AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
        if (HAL_UART_Init (pHandle) != HAL_OK) {
            return eSTATUS_FAILURE;
        }

        if (HAL_UARTEx_SetTxFifoThreshold (pHandle, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK) {
            return eSTATUS_FAILURE;
        }

        if (HAL_UARTEx_SetRxFifoThreshold (pHandle, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK) {
            return eSTATUS_FAILURE;
        }

        if (HAL_UARTEx_EnableFifoMode (pHandle) != HAL_OK) {
            return eSTATUS_FAILURE;
        }
    }
    return eSTATUS_SUCCESS;
}

Uart_t* Uart_GetById (uart_id_t id) {

    for (uint32_t i = 0; i < g_NumUarts; ++i) {
        if (g_Uarts[i].id == id) {
            return &g_Uarts[i];
        }
    }
    return NULL;
}

eSTATUS_t UartPort_Init (UartPort_t* pOutPort) {

    if (!pOutPort) {
        return eSTATUS_FAILURE;
    }
    Uart_t* pUart = Uart_GetById (pOutPort->cfg.id);
    if (!pUart) {
        return eSTATUS_FAILURE;
    }

    /* Re-initialising resets the rings and the UART, so whatever is queued goes
     * out first, at the old baud. GPS relies on this when it changes baud. */
    Uart_FlushPolled (pUart);
    Uart_InitTxRing (&pUart->txPriority, pOutPort->cfg.pTxPriorityBuf, pOutPort->cfg.txPrioritySize);
    Uart_InitTxRing (&pUart->txBulk, pOutPort->cfg.pTxBuf, pOutPort->cfg.txSize);

    uint32_t baudRate = pOutPort->cfg.baudRate;
    if (baudRate) {

        __HAL_UART_DISABLE (&pUart->handle);
        pUart->handle.Init.BaudRate = baudRate;
        if (HAL_UART_Init (&pUart->handle) != HAL_OK) {
            return eSTATUS_FAILURE;
        }
        __HAL_UART_ENABLE (&pUart->handle);
    }

    /* FIFOEN is one bit for both FIFOs, and it repurposes RXNEIE as
     * FIFO-not-empty: still an interrupt per byte, but the ISR can run up to 16
     * byte-times late before the port overruns. HAL_UART_Init above may have
     * cleared it. */
    if (HAL_UARTEx_EnableFifoMode (&pUart->handle) != HAL_OK) {
        return eSTATUS_FAILURE;
    }

    HAL_NVIC_SetPriority (pUart->hardware.irqId, pOutPort->cfg.irqPriority, 0);
    HAL_NVIC_EnableIRQ (pUart->hardware.irqId);
    if (pOutPort->cfg.rxCallback) {
        pUart->rxCtx      = pOutPort->cfg.rxCtx;
        pUart->rxCallback = pOutPort->cfg.rxCallback;
        __HAL_UART_ENABLE_IT (&pUart->handle, UART_IT_RXNE);
    }

    pOutPort->pUart = pUart;
    return eSTATUS_SUCCESS;
}

eSTATUS_t UartPort_Write (UartPort_t* pPort, uint8_t const* pData, uint32_t size) {

    if (!pPort || !pPort->pUart) {
        return eSTATUS_FAILURE;
    }
    return UartPort_Queue (pPort, &pPort->pUart->txBulk, pData, size);
}

eSTATUS_t UartPort_WritePriority (UartPort_t* pPort, uint8_t const* pData, uint32_t size) {

    if (!pPort || !pPort->pUart) {
        return eSTATUS_FAILURE;
    }
    return UartPort_Queue (pPort, &pPort->pUart->txPriority, pData, size);
}

uint32_t UartPort_TxFree (UartPort_t* pPort) {
    return (pPort && pPort->pUart) ? (uint32_t)RingBuffGetFree (&pPort->pUart->txBulk) : 0U;
}

void UartPort_FlushPolled (UartPort_t* pPort) {

    if (pPort && pPort->pUart) {
        Uart_FlushPolled (pPort->pUart);
    }
}