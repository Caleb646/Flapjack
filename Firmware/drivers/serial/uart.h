#ifndef PERIPHS_UART_H
#define PERIPHS_UART_H

#include "hal.h"

#include "core/core.h"

#include "drivers/io/gpio.h"
#include "common/ring_buff.h"

#define UART_1_ID 0U
#define UART_2_ID 1U
#define UART_3_ID 2U
#define UART_4_ID 3U
#define UART_5_ID 4U
#define UART_6_ID 5U

typedef uint8_t uart_id_t;

typedef struct {
    USART_TypeDef* pInstance;
    GPIO_TypeDef* pRx;
    GPIO_TypeDef* pTx;
    uint32_t rxPin;
    uint32_t txPin;
    uint32_t af;
    uint32_t irqId;
    /* RTS/CTS, on the same AF as TX and RX. Only for a UART whose board header
     * names UART_n_CTS_* and UART_n_RTS_*; NULL means no flow control. */
    GPIO_TypeDef* pCts;
    GPIO_TypeDef* pRts;
    uint32_t ctsPin;
    uint32_t rtsPin;
} UartHardware_t;

// ctx is the port's cfg.rxCtx, so one callback can serve several ports.
typedef void (*UartRxCallback_t) (void* ctx, uint8_t const* pData, uint32_t len);

typedef struct {
    uart_id_t id;
    UART_HandleTypeDef handle;
    UartHardware_t hardware;
    UartRxCallback_t rxCallback;
    void* rxCtx;
    /* Each ring has one writer, task code, and one reader: the TC interrupt, or
     * UartPort_FlushPolled with that interrupt off. The reader empties txPriority
     * before it takes anything from txBulk, so a message written to txPriority in
     * one call goes out whole, with nothing from txBulk inside it. */
    RingBuff txPriority;
    RingBuff txBulk;
} Uart_t;

typedef struct UartPort_s {
    Uart_t* pUart;
    struct {
        uart_id_t id;
        uint32_t baudRate;
        UartRxCallback_t rxCallback;
        void* rxCtx;
        uint8_t irqPriority;
        /* Transmit ring storage, owned by the caller. A ring holds one byte
         * less than its size. A port with no bulk ring cannot UartPort_Write,
         * and one with no priority ring cannot UartPort_WritePriority. */
        uint8_t* pTxBuf;
        uint32_t txSize;
        uint8_t* pTxPriorityBuf;
        uint32_t txPrioritySize;
    } cfg;
} UartPort_t;

FJ_DECLARE_SHARED (Uart_t, g_Uarts[]);
FJ_DECLARE_SHARED (uint32_t, g_NumUarts);

eSTATUS_t Uart_InitSystem (void);
Uart_t* Uart_GetById (uart_id_t id);
eSTATUS_t UartPort_Init (UartPort_t* pOutPort);

/*
 * Queue bytes for the TC interrupt to send, and return at once. All or nothing:
 * FAILURE means none of it was queued, because the ring has no room for all of
 * it. Never from an ISR. Two tasks writing the same ring must hold a lock the
 * caller provides.
 */
eSTATUS_t UartPort_Write (UartPort_t* pPort, uint8_t const* pData, uint32_t size);
// The same into the priority ring, which goes out before anything in the bulk ring.
eSTATUS_t UartPort_WritePriority (UartPort_t* pPort, uint8_t const* pData, uint32_t size);

/* Room in the bulk ring. Only the ISR takes bytes out, so under the writers'
 * lock this much is still free for the writes that follow: several writes can
 * then be all or nothing together. */
uint32_t UartPort_TxFree (UartPort_t* pPort);

/*
 * Send everything queued, by polling, and return once the last bit is out. For
 * where the TC interrupt cannot run: before the scheduler starts (BASEPRI can
 * still be masked) and the panic flush. Nothing may write the port meanwhile.
 */
void UartPort_FlushPolled (UartPort_t* pPort);

// clang-format on

#endif // PERIPHS_UART_H
