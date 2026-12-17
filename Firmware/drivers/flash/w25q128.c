#include "drivers/flash/w25q128.h"

#include "target.h"

#include "core/core.h"

#include "drivers/bus/spi.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#if defined(EXT_FLASH_SPI_BUS_ID)

// Instructions, all with 3-byte addresses (the part's power-up default).
#define W25Q_WRITE_ENABLE      0x06U
#define W25Q_READ_STATUS_1     0x05U
#define W25Q_READ_DATA         0x03U // up to 50 MHz, no dummy cycles
#define W25Q_PAGE_PROGRAM      0x02U
#define W25Q_SECTOR_ERASE      0x20U
#define W25Q_ENABLE_RESET      0x66U
#define W25Q_RESET             0x99U
#define W25Q_JEDEC_ID          0x9FU

#define W25Q_STATUS_BUSY       (1U << 0U)

#define W25Q_MANUFACTURER_ID   0xEFU   // Winbond
#define W25Q_DEVICE_ID         0x4018U // W25Q128JV-IQ/JQ; the -IM/JM parts read 0x7018

#define W25Q_RESET_US          30U // tRST
#define W25Q_PROGRAM_MAX_US    3000U
#define W25Q_ERASE_MAX_US      400000U

#define CMD_LEN                4U // instruction and a 24-bit address
#define READ_CHUNK             0xFFFFU // HAL's transfer size is 16 bits

static SpiDev_t s_Dev;

static void W25q_Command (uint8_t* pCmd, uint8_t instruction, uint32_t addr) {

    pCmd[0] = instruction;
    pCmd[1] = (uint8_t)(addr >> 16U);
    pCmd[2] = (uint8_t)(addr >> 8U);
    pCmd[3] = (uint8_t)addr;
}

static eSTATUS_t W25q_WaitIdle (uint32_t timeoutUs) {

    uint32_t const start = GetMicroseconds ();
    do {
        uint8_t xfer[2] = { W25Q_READ_STATUS_1, 0U };
        eSTATUS_t const status = SpiDev_WriteRead (&s_Dev, xfer, xfer, sizeof (xfer));
        if (STATUS_FAIL (status)) {
            return status;
        }
        if ((xfer[1] & W25Q_STATUS_BUSY) == 0U) {
            return eSTATUS_SUCCESS;
        }
        DelayMicroseconds (10U);
    } while ((GetMicroseconds () - start) < timeoutUs);

    return eSTATUS_TIMEOUT;
}

static eSTATUS_t W25q_WriteEnable (void) {

    uint8_t const cmd = W25Q_WRITE_ENABLE;
    return SpiDev_Write (&s_Dev, &cmd, 1U);
}

eSTATUS_t ExtFlash_Init (void) {

    static SerialDeviceDesc_t const desc = {
        .name  = "w25q128",
        .busId = EXT_FLASH_SPI_BUS_ID,
        .spi   = { .pNssPort = EXT_FLASH_SPI_NSS_GPIO_PORT, .nssPin = EXT_FLASH_SPI_NSS_GPIO_PIN },
    };
    RETURN_IF (STATUS_FAIL (SpiDev_Init (&desc, &s_Dev)), eSTATUS_FAILURE, "Failed to initialize SPI device for flash");

    // A reset ends whatever an MCU reset interrupted. It is refused, harmlessly, while an erase or program runs.
    uint8_t const enableReset = W25Q_ENABLE_RESET;
    uint8_t const reset       = W25Q_RESET;
    (void)SpiDev_Write (&s_Dev, &enableReset, 1U);
    (void)SpiDev_Write (&s_Dev, &reset, 1U);
    DelayMicroseconds (W25Q_RESET_US);
    RETURN_IF (STATUS_FAIL (W25q_WaitIdle (W25Q_ERASE_MAX_US)), eSTATUS_TIMEOUT, "Flash stayed busy");

    uint8_t id[4] = { W25Q_JEDEC_ID, 0U, 0U, 0U };
    RETURN_IF (STATUS_FAIL (SpiDev_WriteRead (&s_Dev, id, id, sizeof (id))), eSTATUS_BUS_ERROR, "Failed to read flash ID");
    uint16_t const deviceId = (uint16_t)(((uint16_t)id[2] << 8U) | id[3]);
    if ((id[1] != W25Q_MANUFACTURER_ID) || (deviceId != W25Q_DEVICE_ID)) {
        LOG_ERROR ("Unexpected flash ID 0x%02X 0x%04X", id[1], deviceId);
        return eSTATUS_DEV_ERROR;
    }

    LOG_INFO ("Successfully initialized flash");
    return eSTATUS_SUCCESS;
}

eSTATUS_t ExtFlash_Read (uint32_t addr, uint8_t* pOut, uint32_t size) {

    if (!pOut || ((addr + size) > EXT_FLASH_SIZE_BYTES) || !s_Dev.pBus) {
        return eSTATUS_INVALID_ARG;
    }

    while (size > 0U) {
        uint32_t const len = (size > READ_CHUNK) ? READ_CHUNK : size;
        uint8_t cmd[CMD_LEN];
        W25q_Command (cmd, W25Q_READ_DATA, addr);
        // The flash ignores what is clocked out after the address, so the output buffer doubles as transmit data.
        SpiDevTransaction_t xfers[] = {
            { .pTxData = cmd, .pRxData = cmd, .size = CMD_LEN },
            { .pTxData = pOut, .pRxData = pOut, .size = len },
        };
        eSTATUS_t const status = SpiDev_Transactions (&s_Dev, xfers, ARRAY_SIZE (xfers));
        if (STATUS_FAIL (status)) {
            return status;
        }
        addr += len;
        pOut += len;
        size -= len;
    }
    return eSTATUS_SUCCESS;
}

eSTATUS_t ExtFlash_Program (uint32_t addr, uint8_t const* pData, uint32_t size) {

    if (!pData || ((addr + size) > EXT_FLASH_SIZE_BYTES) || !s_Dev.pBus) {
        return eSTATUS_INVALID_ARG;
    }

    while (size > 0U) {
        // A program wraps within its page rather than crossing into the next, so split at each boundary.
        uint32_t len = EXT_FLASH_PAGE_BYTES - (addr % EXT_FLASH_PAGE_BYTES);
        if (len > size) {
            len = size;
        }

        uint8_t buf[CMD_LEN + EXT_FLASH_PAGE_BYTES];
        W25q_Command (buf, W25Q_PAGE_PROGRAM, addr);
        memcpy (&buf[CMD_LEN], pData, len);

        eSTATUS_t status = W25q_WriteEnable ();
        if (STATUS_OK (status)) {
            status = SpiDev_Write (&s_Dev, buf, (uint16_t)(CMD_LEN + len));
        }
        if (STATUS_OK (status)) {
            status = W25q_WaitIdle (W25Q_PROGRAM_MAX_US);
        }
        if (STATUS_FAIL (status)) {
            return status;
        }

        addr += len;
        pData += len;
        size -= len;
    }
    return eSTATUS_SUCCESS;
}

eSTATUS_t ExtFlash_EraseSector (uint32_t addr) {

    if ((addr >= EXT_FLASH_SIZE_BYTES) || !s_Dev.pBus) {
        return eSTATUS_INVALID_ARG;
    }

    uint8_t cmd[CMD_LEN];
    W25q_Command (cmd, W25Q_SECTOR_ERASE, addr);
    eSTATUS_t status = W25q_WriteEnable ();
    if (STATUS_OK (status)) {
        status = SpiDev_Write (&s_Dev, cmd, CMD_LEN);
    }
    if (STATUS_OK (status)) {
        status = W25q_WaitIdle (W25Q_ERASE_MAX_US);
    }
    return status;
}

#else // board has no external flash

eSTATUS_t ExtFlash_Init (void) {

    return eSTATUS_UNSUPPORTED;
}

eSTATUS_t ExtFlash_Read (uint32_t addr, uint8_t* pOut, uint32_t size) {

    FJ_UNUSED (addr);
    FJ_UNUSED (pOut);
    FJ_UNUSED (size);
    return eSTATUS_UNSUPPORTED;
}

eSTATUS_t ExtFlash_Program (uint32_t addr, uint8_t const* pData, uint32_t size) {

    FJ_UNUSED (addr);
    FJ_UNUSED (pData);
    FJ_UNUSED (size);
    return eSTATUS_UNSUPPORTED;
}

eSTATUS_t ExtFlash_EraseSector (uint32_t addr) {

    FJ_UNUSED (addr);
    return eSTATUS_UNSUPPORTED;
}

#endif // EXT_FLASH_SPI_BUS_ID
