/* Two-slot (A/B) flash record with sequence number and CRC32. A save always
 * overwrites the OLDER slot, so power loss leaves the previous data intact. */
#include <stddef.h>
#include <string.h>
#include "pico/stdlib.h"
#include "pico/flash.h"
#include "hardware/flash.h"
#include "storage.h"

#define MAGIC   0x4D5A5332u
#define VERSION 2u
#define SLOT_A  (PICO_FLASH_SIZE_BYTES - 2 * FLASH_SECTOR_SIZE)
#define SLOT_B  (PICO_FLASH_SIZE_BYTES - FLASH_SECTOR_SIZE)

typedef struct { uint32_t magic, version, length, seq, crc; } header_t;

_Static_assert(sizeof(header_t) + sizeof(persist_t) <= FLASH_SECTOR_SIZE, "record too big");

extern char __flash_binary_end;

static uint8_t image[FLASH_SECTOR_SIZE] __attribute__((aligned(4)));
static uint32_t target;

static uint32_t crc32(const uint8_t *d, size_t n, uint32_t crc) {
    crc = ~crc;
    while (n--) {
        crc ^= *d++;
        for (int k = 0; k < 8; k++) crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1)));
    }
    return ~crc;
}

static uint32_t record_crc(const header_t *h, const uint8_t *payload) {
    return crc32(payload, h->length, crc32((const uint8_t *)&h->seq, sizeof h->seq, 0));
}

static const header_t *slot(uint32_t off) {
    const header_t *h = (const header_t *)(uintptr_t)(XIP_BASE + off);
    if (h->magic != MAGIC || h->version != VERSION || h->length > sizeof(persist_t) ||
        h->length < offsetof(persist_t, code_turn)) return 0;   /* older = shorter */
    return record_crc(h, (const uint8_t *)(h + 1)) == h->crc ? h : 0;
}

static const header_t *newest(uint32_t *off) {
    const header_t *a = slot(SLOT_A), *b = slot(SLOT_B);
    const header_t *best = (a && (!b || (int32_t)(a->seq - b->seq) > 0)) ? a : b;
    if (off) *off = (best == a && a) ? SLOT_A : SLOT_B;
    return best;
}

bool storage_load(persist_t *p) {
    const header_t *h = newest(0);
    if (!h) return false;
    memset(p, 0, sizeof *p);
    memcpy(p, h + 1, h->length);
    return true;
}

static void __not_in_flash_func(write_cb)(void *arg) {
    (void)arg;
    flash_range_erase(target, FLASH_SECTOR_SIZE);
    flash_range_program(target, image, FLASH_SECTOR_SIZE);
}

store_t storage_save(const persist_t *p) {
    if ((uintptr_t)&__flash_binary_end > XIP_BASE + SLOT_A) return STORE_NO_ROOM;
    uint32_t cur = 0;
    const header_t *old = newest(&cur);
    header_t h = { MAGIC, VERSION, sizeof *p, old ? old->seq + 1 : 1, 0 };
    h.crc = record_crc(&h, (const uint8_t *)p);
    memset(image, 0xFF, sizeof image);
    memcpy(image, &h, sizeof h);
    memcpy(image + sizeof h, p, sizeof *p);
    target = old ? (cur == SLOT_A ? SLOT_B : SLOT_A) : SLOT_A;
    if (flash_safe_execute(write_cb, 0, 1000) != PICO_OK) return STORE_FLASH_ERR;
    return slot(target) ? STORE_OK : STORE_VERIFY_ERR;
}
