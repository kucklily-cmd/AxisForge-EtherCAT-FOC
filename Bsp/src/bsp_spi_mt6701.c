/**
 * @file   bsp_spi_mt6701.c
 * @brief  MT6701 的 SPI1 限时接收
 */
#include "bsp_spi_mt6701.h"
#include "spi.h"

#define MT6701_CS_LOW() GPIOD->BSRR = ((uint32_t)GPIO_PIN_2 << 16U)
#define MT6701_CS_HIGH() GPIOD->BSRR = GPIO_PIN_2

/* SPI1 只收模式，5.3125 MHz 下 24 位约需 4.52 μs。另设轮询上限，避免计时器停转后无限等待。 */
#define MT6701_TIMEOUT_US 10U
#define MT6701_POLL_LIMIT 128U
#define MT6701_SPI_ERRORS (SPI_SR_OVR | SPI_SR_MODF | SPI_SR_FRE)

/**
 * @brief  计算一次 SPI 事务内经过的时间。
 * @param[in] start   TIM6 起始计数
 * @return 返回微秒数，允许计数器回绕一次。
 */
static uint32_t elapsed_since(uint32_t start)
{
    uint32_t now = TIM6->CNT;
    return (now >= start) ? now - start : now + 1000U - start;
}

/**
 * @brief  清理 SPI1 接收残留，按 DR、SR 顺序清溢出。
 * @note   最多读取四个残留字节，不等待新数据。
 */
static void discard_rx(void)
{
    for (uint32_t i = 0; i < 4U && (SPI1->SR & SPI_SR_FRLVL); ++i)
    {
        (void)*(volatile uint8_t *)&SPI1->DR;
    }
    if (SPI1->SR & SPI_SR_OVR)
    {
        (void)SPI1->DR;
        (void)SPI1->SR;
    }
}

/**
 * @brief  在轮询次数和时间限制内接收一帧 MT6701 数据。
 * @param[out] frame  24 位原始帧
 * @return 成功时向 frame 写入 24 位原始帧并返回 0，失败返回 1。
 */
uint8_t bsp_spi_mt6701_get(uint32_t *frame)
{
    uint32_t data = 0U;
    uint32_t received = 0U;
    uint32_t polls = MT6701_POLL_LIMIT;
    uint32_t start = TIM6->CNT;
    uint32_t status = SPI1->SR;

    if ((status & (SPI_SR_BSY | SPI_SR_FRLVL | MT6701_SPI_ERRORS)) == 0U)
    {
        MT6701_CS_LOW();
        SPI1->CR1 |= SPI_CR1_SPE;
        while (polls != 0U && elapsed_since(start) < MT6701_TIMEOUT_US)
        {
            --polls;
            status = SPI1->SR;
            if (status & MT6701_SPI_ERRORS)
            {
                break;
            }
            if (status & SPI_SR_RXNE)
            {
                data = (data << 8) | *(volatile uint8_t *)&SPI1->DR;
                if (++received == 3U)
                {
                    break;
                }
            }
        }
    }

    /* 只收模式使能后连续产生时钟。收到第三字节就停 SPI 并释放片选，再等尾部时钟结束。 */
    SPI1->CR1 &= ~SPI_CR1_SPE;
    MT6701_CS_HIGH();
    while ((SPI1->SR & SPI_SR_BSY) && polls != 0U && elapsed_since(start) < MT6701_TIMEOUT_US)
    {
        --polls;
    }
    status |= SPI1->SR;
    discard_rx();
    if (received != 3U || (status & MT6701_SPI_ERRORS))
    {
        return 1U;
    }
    if ((SPI1->SR & SPI_SR_BSY) || elapsed_since(start) >= MT6701_TIMEOUT_US)
    {
        return 1U;
    }
    *frame = data;
    return 0U;
}
