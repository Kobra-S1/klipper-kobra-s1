// HC32F460 flash backend for the Anycubic OTA code
//
// HDSC SDK EFM driver: 8 KiB sector erase and word program. The EFM is locked
// by default and the SDK helpers do not unlock it.
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include "autoconf.h" // CONFIG_FLASH_APP2_ADDRESS
#include "board/irq.h" // irq_save
#include "flash.h" // flash_config
#include "hc32f460_efm.h" // EFM_SectorErase

// Staging area and metadata sector only, so that a stray address can never
// reach the bootloader or the running application
static int
flash_check_range(uint32_t addr, uint32_t len)
{
    uint32_t end = CONFIG_FLASH_OTA_DATA_ADDRESS + CONFIG_FLASH_SECTOR_SIZE;
    return (addr & 3) || addr < CONFIG_FLASH_APP2_ADDRESS || addr + len > end;
}

int
flash_write_byte(struct flash_config *info, uint32_t addr, uint32_t data)
{
    if (flash_check_range(addr, 4))
        return -1;
    irqstatus_t flag = irq_save();
    EFM_Unlock();
    en_result_t res = EFM_SingleProgramRB(addr, data);
    EFM_Lock();
    irq_restore(flag);
    return res == Ok ? 0 : -1;
}

int
flash_erase(struct flash_config *info, uint32_t addr)
{
    uint32_t sector = addr & ~(CONFIG_FLASH_SECTOR_SIZE - 1);
    if (flash_check_range(sector, CONFIG_FLASH_SECTOR_SIZE))
        return -1;
    irqstatus_t flag = irq_save();
    EFM_Unlock();
    en_result_t res = EFM_SectorErase(sector);
    EFM_Lock();
    irq_restore(flag);
    return res == Ok ? 0 : -1;
}
