/**
 * @file axis_store.c
 * @brief 双页参数存储与校验。
 */
#include "axis_store.h"
#include <stddef.h>

/* 小端页头的 16 字节依次存放标识、长度、配置编号和序号。CRC 覆盖页头和有效载荷，最后一个双字用于提交。 */
#define MAGIC 0x31584641u
#define HEADER 16u
#define CHECKSUM (AXIS_STORE_PAGE_BYTES - 16u)
#define COMMIT (AXIS_STORE_PAGE_BYTES - 8u)
#define VALID 0xA5C36996u

/**
 * @brief 按小端序读出四个字节。
 * @param[in] p 待读取的字节
 * @return 返回拼接后的 32 位无符号值。
 */
static uint32_t read32(const volatile uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

/**
 * @brief 组合 Flash 编程所需的双字。
 * @param[in] lo 低 32 位
 * @param[in] hi 高 32 位
 * @return 返回 64 位数据。
 */
static uint64_t pair(uint32_t lo, uint32_t hi)
{
    return ((uint64_t)hi << 32) | lo;
}

/**
 * @brief 计算参数记录的 CRC32 校验值。
 * @param[in] p 起始地址
 * @param[in] size 字节数
 * @return 返回 32 位校验值。
 */
static uint32_t crc32(const volatile uint8_t *p, uint32_t size)
{
    uint32_t crc = 0xFFFFFFFFu;
    while (size-- != 0u)
    {
        crc ^= *p++;
        for (unsigned bit = 0; bit < 8u; ++bit)
        {
            crc = (crc >> 1) ^ ((crc & 1u) ? 0xEDB88320u : 0u);
        }
    }
    return ~crc;
}

/**
 * @brief 核对提交标记、记录头和校验值。
 * @param[in] p 页首
 * @param[in] size 数据长度
 * @param[in] profile 版本与硬件标识
 * @return 记录完整且匹配时返回 1，否则返回 0。
 */
static int valid(const volatile uint8_t *p, uint32_t size, uint32_t profile)
{
    if (read32(p + COMMIT) != VALID || read32(p + COMMIT + 4u) != ~VALID || read32(p) != MAGIC ||
        read32(p + 4u) != size || read32(p + 8u) != profile)
    {
        return 0;
    }
    uint32_t crc = read32(p + CHECKSUM);
    return read32(p + CHECKSUM + 4u) == ~crc && crc32(p, HEADER + size) == crc;
}

/**
 * @brief 选择两页中最新的有效参数记录。
 * @param[in] pages 两页起始地址
 * @param[in] size 字节数
 * @param[in] profile 版本与硬件标识
 * @return 返回槽号 0 或 1，两页均无效返回 -1。
 * @note 按无符号差值比较序号，使序号回绕后仍能选择较新的记录。
 */
static int latest(const volatile uint8_t *pages[2], uint32_t size, uint32_t profile)
{
    int a = valid(pages[0], size, profile);
    int b = valid(pages[1], size, profile);
    if (!a)
    {
        return b ? 1 : -1;
    }
    if (!b)
    {
        return 0;
    }
    uint32_t delta = read32(pages[1] + 12u) - read32(pages[0] + 12u);
    return (delta != 0u && delta < 0x80000000u) ? 1 : 0;
}

/**
 * @brief 读取与当前配置匹配的最新参数记录。
 * @param[out] data 参数缓冲区
 * @param[in] size 字节数
 * @param[in] profile 版本与硬件标识
 * @return 成功时复制到 data 并返回 1，失败返回 0 且不改动 data。
 */
int axis_store_load(void *data, uint32_t size, uint32_t profile)
{
    const volatile uint8_t *pages[2] = {axis_flash_view(0), axis_flash_view(1)};
    if (!data || !size || size > AXIS_STORE_MAX_BYTES || !pages[0] || !pages[1])
    {
        return 0;
    }
    int slot = latest(pages, size, profile);
    if (slot < 0)
    {
        return 0;
    }
    for (uint32_t i = 0; i < size; ++i)
    {
        ((uint8_t *)data)[i] = pages[slot][HEADER + i];
    }
    return 1;
}

/**
 * @brief 逐字节核对参数页数据区与源缓冲区。
 * @param[in] page 页首
 * @param[in] src 源数据
 * @param[in] size 比较长度
 * @return 内容相同返回 1，否则返回 0。
 */
static int matches(const volatile uint8_t *page, const uint8_t *src, uint32_t size)
{
    for (uint32_t i = 0; i < size; ++i)
    {
        if (page[HEADER + i] != src[i])
        {
            return 0;
        }
    }
    return 1;
}

/**
 * @brief 将参数写入备用页并在校验后提交。
 * @param[in] data 待保存的参数
 * @param[in] size 字节数
 * @param[in] profile 版本与硬件标识
 * @return 成功或无需重复写入返回 1，失败返回 0。
 */
int axis_store_save(const void *data, uint32_t size, uint32_t profile)
{
    const volatile uint8_t *pages[2] = {axis_flash_view(0), axis_flash_view(1)};
    const uint8_t *src = (const uint8_t *)data;
    if (!src || !size || size > AXIS_STORE_MAX_BYTES || !pages[0] || !pages[1])
    {
        return 0;
    }
    int prev = latest(pages, size, profile);
    if (prev >= 0 && matches(pages[prev], src, size))
    {
        return 1;
    }

    /* 第一次迁移时保留旧版最后一个有效副本，直到新页提交。 */
    for (unsigned version = profile >> 24; prev < 0 && version > 2 && version <= 5; --version)
    {
        uint32_t legacy = (profile & 0xffffffu) | ((version - 1) << 24);
        for (unsigned i = 0; i < 2; ++i)
        {
            uint32_t bytes = read32(pages[i] + 4u);
            if (bytes && bytes <= AXIS_STORE_MAX_BYTES && valid(pages[i], bytes, legacy))
            {
                prev = latest(pages, bytes, legacy);
                break;
            }
        }
    }
    /* 始终写另一页，保留上次有效记录，直到新页写入并校验完成。 */
    uint32_t slot = (prev == 0) ? 1u : 0u;
    const volatile uint8_t *p = pages[slot];
    uint32_t seq = (prev < 0) ? 1u : read32(pages[prev] + 12u) + 1u;
    if (!axis_flash_erase(slot))
    {
        return 0;
    }
    for (uint32_t i = 0; i < AXIS_STORE_PAGE_BYTES; i += 4u)
    {
        if (read32(p + i) != 0xFFFFFFFFu)
        {
            return 0;
        }
    }
    if (!axis_flash_program(slot, 0, pair(MAGIC, size)) ||
        !axis_flash_program(slot, 8, pair(profile, seq)))
    {
        return 0;
    }

    for (uint32_t i = 0; i < size; i += 8u)
    {
        uint64_t word = 0;
        for (uint32_t j = 0; j < 8u && i + j < size; ++j)
        {
            word |= (uint64_t)src[i + j] << (8u * j);
        }
        if (!axis_flash_program(slot, HEADER + i, word))
        {
            return 0;
        }
    }
    if (read32(p) != MAGIC || read32(p + 4u) != size || read32(p + 8u) != profile ||
        read32(p + 12u) != seq || !matches(p, src, size))
    {
        return 0;
    }

    uint32_t crc = crc32(p, HEADER + size);
    if (!axis_flash_program(slot, CHECKSUM, pair(crc, ~crc)) || read32(p + CHECKSUM) != crc ||
        read32(p + CHECKSUM + 4u) != ~crc || !axis_flash_program(slot, COMMIT, pair(VALID, ~VALID)))
    {
        return 0;
    }
    return valid(p, size, profile);
}
