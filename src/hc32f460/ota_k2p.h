// Anycubic Kobra 2 Pro hooks for the MCU OTA code
#ifndef __HC32F460_OTA_K2P_H
#define __HC32F460_OTA_K2P_H

#include <stdint.h>
#include "flash.h" // flash_config

struct k2p_ota_chunk {
    uint32_t pos;         // file position the chunk is written at
    uint32_t end;         // position after the chunk, as the host sent it
    const uint8_t *data;
    uint32_t len;
};

// Sectors count from the staging base; the metadata sector is the last one
// allowed. "erased" is a bitmask of the sectors erased in this transfer.
// Returns nonzero on failure.
int k2p_ota_erase(struct flash_config *cfg, uint32_t *erased, uint32_t sector);

// Validates a chunk and erases the sectors it is the first to touch.
// Returns nonzero if the chunk must not be written.
int k2p_ota_prepare_chunk(struct flash_config *cfg, uint32_t *erased,
                          const struct k2p_ota_chunk *chunk);

// True if the staged file holds an image with this CRC32 that the bootloader
// can start
int k2p_ota_image_ok(uint32_t file_len, uint32_t crc32);

#endif
