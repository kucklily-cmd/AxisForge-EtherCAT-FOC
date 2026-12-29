/**
 * @file   bsp_spi_mt6701.h
 * @brief  MT6701 的 SPI1 限时接收
 */
#ifndef __BSP_SPI_MT6701_H
#define __BSP_SPI_MT6701_H

#include <stdint.h>
/* 24 位串行帧中有 14 位单圈角度，剩余位为状态和校验。 */
#define MT6701_RESOLUTION_BITS 14U
#define MT6701_COUNTER_MAX (1U << MT6701_RESOLUTION_BITS)

/* 仅负责接收原始帧，返回 0 表示传输完成。状态和 CRC 由 encoder_decode 校验。 */
uint8_t bsp_spi_mt6701_get(uint32_t *frame);
#endif
