// Drives the MCU OTA commands like the host does, against a NOR flash model
// (programming only clears bits). Built once per board, SIM_K2P selects.
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include "autoconf.h"
#include "sim.h"

void command_config_ota(uint32_t *args);
void command_ota_start(uint32_t *args);
void command_ota_erase(uint32_t *args);
void command_ota_transfer_response(uint32_t *args);
void ota_task(void);

#define STATUS_ERASED 0x04
#define STATUS_FINISH 0x20
#define STATUS_ERROR 0x40
#define EC_WRITE_ERR 22
#define EC_CRC_ERR 24
#define CHUNK 48
#define STAGING CONFIG_FLASH_APP2_ADDRESS
#define METADATA ((uint8_t *)(uintptr_t)CONFIG_FLASH_OTA_DATA_ADDRESS)

#ifdef SIM_K2P
#define FLASH_BASE 0x12000
#define FLASH_LEN 0x2E000
#define SECTOR 0x2000
#define VECTOR_SP 0x20000000u
#define VECTOR_RESET 0x000080e9u
#else
#define FLASH_BASE 0x08000000
#define FLASH_LEN 0x20000
#define SECTOR 0x800
#define VECTOR_SP 0x20005000u
#define VECTOR_RESET 0x08008101u
#endif

void *sim_oid;
uint8_t *sim_data;
static int status, error, request = -1, unlocked, failures;

void *oid_alloc(uint8_t oid, void *type, uint16_t size) {
    return sim_oid = calloc(1, size);
}

void sim_sendf(const char *fmt, ...) {
    va_list va;
    va_start(va, fmt);
    if (!strncmp(fmt, "ota_status ", 11)) {
        va_arg(va, int); va_arg(va, int);
        status = va_arg(va, int);
        error = va_arg(va, int);
    } else if (!strncmp(fmt, "ota_transfer ", 13)) {
        va_arg(va, int);
        request = va_arg(va, int);
    }
    va_end(va);
}

void NVIC_SystemReset(void) {}
void EFM_Unlock(void) { unlocked = 1; }
void EFM_Lock(void) { unlocked = 0; }

static en_result_t program(uint32_t addr, uint32_t data) {
    uint32_t *word = (void *)(uintptr_t)addr;
    *word &= data;
    return *word == data ? Ok : Error;
}
static void erase(uint32_t addr) {
    memset((void *)(uintptr_t)(addr & ~(SECTOR - 1)), 0xff, SECTOR);
}

#ifdef SIM_K2P
en_result_t EFM_SingleProgramRB(uint32_t addr, uint32_t data) {
    return unlocked ? program(addr, data) : Error;
}
en_result_t EFM_SectorErase(uint32_t addr) {
    if (!unlocked)
        return Error;
    erase(addr);
    return Ok;
}
#else
#include "stm32/flash.h"
int flash_write_byte(struct flash_config *f, uint32_t addr, uint32_t data) {
    return program(addr, data) == Ok ? 0 : -1;
}
int flash_erase(struct flash_config *f, uint32_t addr) {
    erase(addr);
    return 0;
}
#endif

static uint32_t crc32_of(const uint8_t *data, uint32_t len) {
    uint32_t crc = 0xffffffff;
    while (len--) {
        crc ^= *data++;
        for (int i = 0; i < 8; i++)
            crc = (crc >> 1) ^ (0xedb88320 & -(crc & 1));
    }
    return ~crc;
}

// [payload][8 hex CRC][\n]
static uint8_t file[0x10000];
static uint32_t make_image(uint32_t payload, uint32_t reset, uint32_t seed) {
    for (uint32_t i = 0; i < payload; i++)
        file[i] = (seed = seed * 1103515245 + 12345) >> 16;
    uint32_t vectors[2] = { VECTOR_SP, reset };
    memcpy(file, vectors, sizeof(vectors));
    char tail[10];
    snprintf(tail, sizeof(tail), "%08X\n", crc32_of(file, payload));
    memcpy(&file[payload], tail, 9);
    return payload + 9;
}

enum fault { NONE, CORRUPT_CHUNK, WRONG_OFFSET, ODD_LENGTH };

// Runs one update of version 1.1.0; leaves the outcome in status/error
static void update(uint32_t len, enum fault fault) {
    uint32_t start[] = { 0, crc32_of(file, len - 9), 1, 1, 0 };
    uint32_t go[] = { 0, 0, 1 };
    command_ota_start(start);
    request = -1;
    command_ota_erase(go);
    while (request >= 0) {
        uint32_t pos = request, n = len - pos < CHUNK ? len - pos : CHUNK;
        uint8_t chunk[CHUNK];
        memcpy(chunk, &file[pos], n);
        uint32_t args[] = { 0, pos + n, n, 0 };
        if (pos == 10 * CHUNK) {
            if (fault == CORRUPT_CHUNK)
                chunk[5] ^= 1;
            if (fault == WRONG_OFFSET)
                args[1] += CHUNK;
            if (fault == ODD_LENGTH)
                args[2] = n - 2;
        }
        sim_data = chunk;
        request = -1;
        command_ota_transfer_response(args);
        if (!n)
            break;
    }
}

static void check(int ok, const char *what) {
    if (!ok) {
        printf("FAIL: %s (status %d, error %d)\n", what, status, error);
        failures++;
    }
}

static int staged(uint32_t len) {
    return !memcmp((void *)(uintptr_t)STAGING, file, len - 1);
}

// flag, major, minor, patch stored as one little-endian word: the bootloader
// takes the pending flag from the fourth byte
static int pending(void) {
    return METADATA[3] == 1 && status == STATUS_FINISH;
}

static void boot(int blank) {
    if (blank)
        memset((void *)(uintptr_t)FLASH_BASE, 0xff, FLASH_LEN);
    free(sim_oid);
    uint32_t oid = 0;
    command_config_ota(&oid);
}

int main(void) {
    void *base = (void *)(uintptr_t)FLASH_BASE;
    if (mmap(base, FLASH_LEN, PROT_READ | PROT_WRITE,
             MAP_FIXED | MAP_PRIVATE | MAP_ANONYMOUS, -1, 0) != base) {
        perror("mmap of the flash model");
        return 1;
    }

    boot(1);
    uint32_t len = make_image(28000, VECTOR_RESET, 1);
    update(len, NONE);
    check(status == STATUS_FINISH && staged(len), "update is staged");
    check(pending() && METADATA[2] == 1 && METADATA[1] == 1 && !METADATA[0],
          "version 1.1.0 is marked pending for the bootloader");

#ifdef SIM_K2P
    // The STM32 build never erases the staging area itself, so only the K2P
    // can take a second update in this model
    len = make_image(28000, VECTOR_RESET, 2);
    update(len, NONE);
    check(status == STATUS_FINISH && staged(len),
          "second update over a used staging area");

    uint32_t erase_meta[] = { 0, 22, 0 }, erase_past[] = { 0, 23, 0 };
    command_ota_erase(erase_meta);
    ota_task();
    check(status == STATUS_ERASED && METADATA[0] == 0xff,
          "the host may erase the metadata sector");
    command_ota_erase(erase_past);
    ota_task();
    check(status == STATUS_ERROR, "erase past the metadata sector is refused");

    struct { enum fault fault; int code; const char *what; } faults[] = {
        { CORRUPT_CHUNK, EC_CRC_ERR, "a corrupted chunk is not installed" },
        { WRONG_OFFSET, EC_WRITE_ERR, "a chunk out of order is refused" },
        { ODD_LENGTH, EC_WRITE_ERR, "a ragged chunk is refused" },
    };
    for (int i = 0; i < 3; i++) {
        boot(1);
        len = make_image(28000, VECTOR_RESET, 3);
        update(len, faults[i].fault);
        check(status == STATUS_ERROR && error == faults[i].code
              && METADATA[3] != 1, faults[i].what);
    }

    boot(1);
    len = make_image(40948, VECTOR_RESET, 4);
    update(len, NONE);
    check(status == STATUS_FINISH && staged(len),
          "the largest file that fits the application region");

    boot(1);
    len = make_image(40952, VECTOR_RESET, 5);
    update(len, NONE);
    check(status == STATUS_ERROR && error == EC_WRITE_ERR && METADATA[3] != 1,
          "a file longer than the application region is refused");

    boot(1);
    len = make_image(28000, 0x0800ceb5, 6);
    update(len, NONE);
    check(status == STATUS_ERROR && error == EC_CRC_ERR && METADATA[3] != 1,
          "an STM32 image is not installed");
#endif

    printf("%d failure(s)\n", failures);
    return failures != 0;
}
