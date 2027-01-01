// HC32F460 flash backend for the Anycubic OTA code, with the part of the
// stm32/flash.h API that the OTA code uses
#ifndef __HC32F460_FLASH_H
#define __HC32F460_FLASH_H

#include <stdint.h>

struct flash_config {
    int force_erase;
};

// Both return nonzero on failure and refuse addresses outside the staging
// area and the metadata sector
int flash_write_byte(struct flash_config *info, uint32_t addr, uint32_t data);
int flash_erase(struct flash_config *info, uint32_t addr);

#endif // __HC32F460_FLASH_H
