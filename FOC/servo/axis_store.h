/**
 * @file axis_store.h
 * @brief 双页参数存储与校验。
 */
#ifndef AXIS_STORE_H
#define AXIS_STORE_H

#include <stdint.h>

#define AXIS_STORE_PAGE_BYTES 2048u
#define AXIS_STORE_MAX_BYTES (AXIS_STORE_PAGE_BYTES - 32u)

/* 仅限主循环串行调用，保存时保持停机且数据不变。profile 区分布局、电机及硬件版本，读取成功后仍须校验参数范围。 */
int axis_store_load(void *data, uint32_t size, uint32_t profile);
int axis_store_save(const void *data, uint32_t size, uint32_t profile);

/* 板端和主机测试分别提供存储后端，二者只链接一个。槽号为 0 或 1，写入按双字对齐。 */
const volatile uint8_t *axis_flash_view(uint32_t slot);
int axis_flash_erase(uint32_t slot);
int axis_flash_program(uint32_t slot, uint32_t offset, uint64_t word);

#endif
