// Anycubic Kobra 2 Pro rules for the MCU OTA code (src/otacmd.c): what its
// bootloader and flash layout need on top of the protocol shared with the
// Kobra S1.
//
// APP1 0x8000-0x11fff runs, APP2 0x12000-0x3dfff receives the update and the
// bootloader copies it from there, 0x3e000 is the metadata sector.
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include "autoconf.h" // CONFIG_FLASH_APP2_ADDRESS
#include "board/irq.h" // irq_disable
#include "command.h" // DECL_COMMAND_FLAGS
#include "generic/armcm_timer.h" // udelay
#include "internal.h" // NVIC_SystemReset
#include "ota_k2p.h" // k2p_ota_erase

#define SECTOR_SIZE CONFIG_FLASH_SECTOR_SIZE
#define METADATA_SECTOR \
    ((CONFIG_FLASH_OTA_DATA_ADDRESS - CONFIG_FLASH_APP2_ADDRESS) / SECTOR_SIZE)
// The file ends with 8 hex CRC digits and a newline
#define TRAILER_SIZE 9
// All of the HC32F460 SRAM: a new image may use more of it than this build
#define SRAM_END 0x20027000

int
k2p_ota_erase(struct flash_config *cfg, uint32_t *erased, uint32_t sector)
{
    if (sector > METADATA_SECTOR
        || flash_erase(cfg, CONFIG_FLASH_APP2_ADDRESS + sector * SECTOR_SIZE))
        return -1;
    *erased |= 1 << sector;
    return 0;
}

int
k2p_ota_prepare_chunk(struct flash_config *cfg, uint32_t *erased,
                      const struct k2p_ota_chunk *chunk)
{
    // Whole words, or the tail of the file with its newline, which is not
    // written. Anything else would read past the command buffer.
    uint32_t tail = chunk->len & 3;
    if (tail > 1 || (tail && chunk->data[chunk->len - 1] != '\n'))
        return -1;
    // A lost or repeated chunk would shift the rest of the image
    if (chunk->end != chunk->pos + chunk->len)
        return -1;
    // The whole file, trailer included, must fit the application region
    if (chunk->pos + chunk->len > CONFIG_FLASH_SIZE)
        return -1;

    // Hosts need not erase the staging area first (mcu_ota_flasher.py and
    // earlier builds of this firmware do not ask), so erase on first write
    uint32_t end = chunk->pos + chunk->len - tail;
    for (uint32_t pos = chunk->pos; pos < end; pos += 4) {
        uint32_t sector = pos / SECTOR_SIZE;
        if (!(*erased & (1 << sector)) && k2p_ota_erase(cfg, erased, sector))
            return -1;
    }
    return 0;
}

static uint32_t
crc32(const uint8_t *data, uint32_t len)
{
    uint32_t crc = 0xffffffff;
    while (len--) {
        crc ^= *data++;
        for (int i = 0; i < 8; i++)
            crc = (crc >> 1) ^ (0xedb88320 & -(crc & 1));
    }
    return ~crc;
}

int
k2p_ota_image_ok(uint32_t file_len, uint32_t expected_crc32)
{
    // Room for the vector table, and the word alignment of the file format
    if (file_len < TRAILER_SIZE + 8 || (file_len - TRAILER_SIZE) & 3)
        return 0;
    uint32_t len = file_len - TRAILER_SIZE;
    const uint32_t *vectors = (void*)CONFIG_FLASH_APP2_ADDRESS;
    uint32_t sp = vectors[0], reset = vectors[1];
    return (sp > CONFIG_RAM_START && sp <= SRAM_END
            && reset >= CONFIG_FLASH_APPLICATION_ADDRESS
            && reset < CONFIG_FLASH_APPLICATION_ADDRESS + len
            && crc32((const uint8_t *)vectors, len) == expected_crc32);
}

// Reply, then reset into the bootloader at 0x0
void
command_bootloader_query_entery(uint32_t *args)
{
    sendf("bootloader_entery oid=%c status=%c", args[0], 1);
    // The reply goes out from the TX interrupt; let it drain before the reset
    udelay(10000);
    irq_disable();
    NVIC_SystemReset();
}
DECL_COMMAND_FLAGS(command_bootloader_query_entery, HF_IN_SHUTDOWN,
                   "bootloader_query_entery oid=%c");
