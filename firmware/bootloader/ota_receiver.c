/* Receives OTA chunks over micro-ROS and stages them into Slot 1. */
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <stdbool.h>

#define OTA_CHUNK_SIZE   512u
#define SLOT1_BASE       0x00100000u
#define SLOT1_SIZE       0x000F0000u

extern int flash_erase_slot1(void);
extern int flash_write(uint32_t addr, const uint8_t *data, size_t len);
extern void mcuboot_set_pending(void);
extern void system_reset(void);
extern uint32_t crc32_update(uint32_t crc, const uint8_t *d, size_t n);

typedef struct {
    uint32_t expected_size;
    uint32_t expected_crc;
    uint32_t received;
    uint32_t crc;
    bool     in_progress;
} ota_ctx_t;

static ota_ctx_t ctx;

int ota_begin(uint32_t size, uint32_t crc)
{
    if (size == 0 || size > SLOT1_SIZE) return -1;
    if (flash_erase_slot1() != 0) return -2;
    ctx.expected_size = size;
    ctx.expected_crc  = crc;
    ctx.received = 0;
    ctx.crc = 0xFFFFFFFFu;
    ctx.in_progress = true;
    return 0;
}

int ota_chunk(uint32_t offset, const uint8_t *data, size_t len)
{
    if (!ctx.in_progress) return -1;
    if (offset != ctx.received) return -2;              /* enforce in-order */
    if (offset + len > ctx.expected_size) return -3;
    if (flash_write(SLOT1_BASE + offset, data, len) != 0) return -4;
    ctx.crc = crc32_update(ctx.crc, data, len);
    ctx.received += (uint32_t)len;
    return 0;
}

int ota_finish(void)
{
    if (!ctx.in_progress) return -1;
    if (ctx.received != ctx.expected_size) return -2;
    if ((ctx.crc ^ 0xFFFFFFFFu) != ctx.expected_crc) return -3;
    ctx.in_progress = false;
    mcuboot_set_pending();
    system_reset();
    return 0; /* not reached */
}
