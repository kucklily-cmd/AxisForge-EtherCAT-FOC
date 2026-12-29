/* gcc -std=c99 -Wall -Wextra -Werror -IFOC/servo FOC/servo/axis_store.c tests/test_store.c -o test_store */
#include "axis_store.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint8_t flash[2][AXIS_STORE_PAGE_BYTES];
static int enabled = 1;
static unsigned erases;
static unsigned writes;
static unsigned fail_write;
static unsigned corrupt_write;
static int fail_erase;

const volatile uint8_t *axis_flash_view(uint32_t slot)
{
    assert(slot < 2);
    return enabled ? flash[slot] : NULL;
}

int axis_flash_erase(uint32_t slot)
{
    assert(slot < 2 && enabled);
    ++erases;
    memset(flash[slot], 0xff, fail_erase ? 16 : AXIS_STORE_PAGE_BYTES);
    return !fail_erase;
}

int axis_flash_program(uint32_t slot, uint32_t offset, uint64_t word)
{
    assert(slot < 2 && enabled && offset % 8 == 0 && offset <= AXIS_STORE_PAGE_BYTES - 8);
    ++writes;
    for (unsigned i = 0; i < 8; i++) {
        assert(flash[slot][offset + i] == 0xff);
        flash[slot][offset + i] = (uint8_t)(word >> (8 * i));
        if (writes == fail_write && i == 3) return 0;
    }
    if (writes == corrupt_write) flash[slot][offset] ^= 1;
    return 1;
}

static void expect(const uint8_t *src, uint32_t size, uint32_t profile)
{
    uint8_t out[AXIS_STORE_MAX_BYTES + 2];
    memset(out, 0xcc, sizeof(out));
    assert(axis_store_load(out + 1, size, profile));
    assert(out[0] == 0xcc && out[size + 1] == 0xcc);
    assert(memcmp(out + 1, src, size) == 0);
}

int main(void)
{
    uint8_t src[AXIS_STORE_MAX_BYTES + 1];
    uint8_t backup[] = {0, 1, 2, 3, 4, 5, 6, 7, 8};
    uint8_t result[sizeof(backup)] = {42};
    const uint32_t size = sizeof(backup);
    const uint32_t profile = 0x01040006u;
    memset(flash, 0xff, sizeof(flash));
    for (unsigned i = 0; i < sizeof(src); i++) src[i] = (uint8_t)(i + 17);

    assert(!axis_store_load(result, size, profile));
    assert(!axis_store_save(NULL, size, profile));
    assert(!axis_store_save(src, 0, profile));
    assert(!axis_store_save(src, sizeof(src), profile));
    assert(!axis_store_load(result, UINT32_MAX, profile));
    enabled = 0;
    assert(!axis_store_save(src, size, profile));
    assert(!axis_store_load(result, size, profile));
    enabled = 1;
    assert(erases == 0);

    assert(axis_store_save(backup, size, profile));
    expect(backup, size, profile);
    assert(!axis_store_load(result, size, profile + 1));
    assert(!axis_store_load(result, size - 1, profile));
    assert(result[0] == 42);
    assert(axis_store_save(backup, size, profile));
    assert(erases == 1);

    /* 记录包含两个头部双字、两个数据双字及校验和提交双字。逐个边界注入断写和位错误。 */
    assert(writes == 6);
    for (unsigned i = 1; i <= 6; ++i) {
        fail_write = writes + i;
        assert(!axis_store_save(src + 1, size, profile));
        expect(backup, size, profile);
        fail_write = 0;
        corrupt_write = writes + i;
        assert(!axis_store_save(src + 1, size, profile));
        expect(backup, size, profile);
        corrupt_write = 0;
    }
    assert(axis_store_save(src + 1, size, profile));
    expect(src + 1, size, profile);
    fail_erase = 1;
    assert(!axis_store_save(backup, size, profile));
    expect(src + 1, size, profile);
    fail_erase = 0;
    assert(axis_store_save(backup, size, profile));
    expect(backup, size, profile);
    flash[0][16] ^= 1;
    expect(src + 1, size, profile);
    flash[1][12] ^= 1;
    assert(!axis_store_load(result, size, profile));
    assert(result[0] == 42);

    assert(axis_store_save(src + 1, AXIS_STORE_MAX_BYTES, profile));
    expect(src + 1, AXIS_STORE_MAX_BYTES, profile);
    assert(axis_store_save(src, 1, profile + 1));
    expect(src, 1, profile + 1);
    memset(flash, 0xff, sizeof(flash));
    assert(axis_store_save(backup, size, 0x02010104));
    fail_write = writes + 2;
    assert(!axis_store_save(src, size+4, 0x03010104));
    expect(backup, size, 0x02010104);
    fail_write = 0;
    assert(axis_store_save(src, size+4, 0x03010104));
    expect(src, size+4, 0x03010104);
    expect(backup, size, 0x02010104);
    puts("axis_store: PASS");
    return 0;
}
