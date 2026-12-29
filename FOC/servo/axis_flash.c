/**
 * @file axis_flash.c
 * @brief STM32 参数区读写。
 */
#include "axis_store.h"
#include "stm32g4xx_hal.h"

#if !defined(STM32G474xx) || FLASH_PAGE_SIZE != AXIS_STORE_PAGE_BYTES
#error Reserve and verify two parameter pages before using another target
#endif

/**
 * @brief 核对 Flash 容量、分区方式和访问上下文。
 * @param[in] slot 参数槽号（0 或 1）
 * @return 符合当前存储布局时返回 1，否则返回 0。
 * @note 第二存储区末两页留给参数，程序区须在 0x0807F000 前结束。直接检查容量值，避免将 0xFFFF 误认为 512 KiB。
 */
static int available(uint32_t slot)
{
    return slot < 2u && __get_IPSR() == 0u && *(volatile const uint16_t *)FLASHSIZE_BASE == 512u &&
           (FLASH->OPTR & FLASH_OPTR_DBANK) != 0u && __HAL_RCC_SYSCFG_IS_CLK_ENABLED() &&
           (SYSCFG->MEMRMP & SYSCFG_MEMRMP_FB_MODE) == 0u && (FLASH->SR & FLASH_SR_BSY) == 0u;
}

/**
 * @brief 定位参数槽对应的 Flash 页。
 * @param[in] slot 参数槽号
 * @return 返回只读页首地址，布局不匹配时返回 NULL。
 */
const volatile uint8_t *axis_flash_view(uint32_t slot)
{
    if (!available(slot))
    {
        return NULL;
    }
    return (const volatile uint8_t *)(0x0807F000u + slot * AXIS_STORE_PAGE_BYTES);
}

/**
 * @brief 检查中断屏蔽状态和 Flash 锁后尝试解锁。
 * @param[in] slot 待写槽号
 * @return 满足条件且解锁成功返回 1，否则返回 0。
 * @note HAL 超时依赖持续运行的时基。擦写时不可屏蔽中断，也不可复用其他调用者已解锁的 Flash。
 */
static int begin_write(uint32_t slot)
{
    return available(slot) && __get_PRIMASK() == 0u && __get_BASEPRI() == 0u &&
           __get_FAULTMASK() == 0u && (FLASH->CR & FLASH_CR_LOCK) != 0u && HAL_FLASH_Unlock() == HAL_OK;
}

/**
 * @brief 擦除一个参数槽并重新锁定 Flash。
 * @param[in] slot 槽号
 * @return 擦除和上锁均成功返回 1，否则返回 0。
 */
int axis_flash_erase(uint32_t slot)
{
    FLASH_EraseInitTypeDef erase = {0};
    uint32_t error = 0;
    if (!begin_write(slot))
    {
        return 0;
    }
    erase.TypeErase = FLASH_TYPEERASE_PAGES;
    erase.Banks = FLASH_BANK_2;
    erase.Page = 126u + slot;
    erase.NbPages = 1u;
    HAL_StatusTypeDef status = HAL_FLASHEx_Erase(&erase, &error);
    return HAL_FLASH_Lock() == HAL_OK && status == HAL_OK && error == 0xFFFFFFFFu;
}

/**
 * @brief 向参数槽写入一个对齐双字。
 * @param[in] slot 槽号
 * @param[in] offset 页内字节偏移
 * @param[in] word  64 位数据
 * @return 写入和上锁均成功返回 1，否则返回 0。
 */
int axis_flash_program(uint32_t slot, uint32_t offset, uint64_t word)
{
    if ((offset & 7u) || offset > AXIS_STORE_PAGE_BYTES - 8u || !begin_write(slot))
    {
        return 0;
    }
    uint32_t address = 0x0807F000u + slot * AXIS_STORE_PAGE_BYTES + offset;
    HAL_StatusTypeDef status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, address, word);
    return HAL_FLASH_Lock() == HAL_OK && status == HAL_OK;
}
