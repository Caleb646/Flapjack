#ifndef DRIVERS_FLASH_W25Q128_H
#define DRIVERS_FLASH_W25Q128_H

/*
 * W25Q128JV 16 MB NOR flash for logs (Design/V4/plan.md). NOR, so there are no
 * bad blocks to manage: erase a 4 KB sector to all 0xFF, then program it in
 * any order, up to a 256-byte page per command.
 *
 * Every call blocks until the part is idle again, by polling: up to 3 ms for a
 * page program and 400 ms for a sector erase (datasheet maxima).
 */

#include "core/core.h"

#include <stdint.h>

#define EXT_FLASH_SIZE_BYTES   (16UL * 1024UL * 1024UL)
#define EXT_FLASH_SECTOR_BYTES 4096UL
#define EXT_FLASH_PAGE_BYTES   256UL

eSTATUS_t ExtFlash_Init (void);
eSTATUS_t ExtFlash_Read (uint32_t addr, uint8_t* pOut, uint32_t size);
/* The bytes must already be erased; programming can only clear bits. */
eSTATUS_t ExtFlash_Program (uint32_t addr, uint8_t const* pData, uint32_t size);
/* Erases the 4 KB sector holding addr. */
eSTATUS_t ExtFlash_EraseSector (uint32_t addr);

#endif // DRIVERS_FLASH_W25Q128_H
