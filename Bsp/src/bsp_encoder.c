/**
 * @file   bsp_encoder.c
 * @brief  MT6701 帧检查与角度解码
 */
#include "bsp_spi_mt6701.h"
#include "bsp_encoder.h"

/**
 * @brief  读取 MT6701 帧并检查通信和传感器状态。
 * @param[out] count  编码器位置码
 * @return 成功时写入 count 并返回 ENC_OK，失败时返回原因。
 */
EncoderStatus bsp_encoder_read(uint16_t *count)
{
    static unsigned zero_frames;
    uint32_t frame;
    if (bsp_spi_mt6701_get(&frame))
    {
        return ENC_OFFLINE;
    }
    /* 过零时可能出现全零帧，连续第三帧全零才判离线。 */
    if (frame)
    {
        zero_frames = 0;
    }
    else if (zero_frames >= 2)
    {
        return ENC_OFFLINE;
    }
    else
    {
        ++zero_frames;
    }
    return encoder_decode(frame, count);
}
