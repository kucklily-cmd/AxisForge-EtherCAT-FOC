/**
 * @file   bsp_encoder.h
 * @brief  MT6701 帧检查与角度解码
 */
#ifndef _BSP_ENCODER_H_
#define _BSP_ENCODER_H_

#include "axis_encoder.h"
/* 仅在返回 ENC_OK 时更新 14 位角度计数。 */
EncoderStatus bsp_encoder_read(uint16_t *count);
#endif
