/**
 * @file   bsp_led.h
 * @brief  状态指示灯控制
 */
#ifndef _BSP_LED_H_
#define _BSP_LED_H_

#include "bsp.h"

/* 指示灯按 1～3 编号，高电平点亮。 */
void bsp_LedOn(uint8_t _no);
void bsp_LedOff(uint8_t _no);
void bsp_LedToggle(uint8_t _no);
uint8_t bsp_IsLedOn(uint8_t _no);

#endif
