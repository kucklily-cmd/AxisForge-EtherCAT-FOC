/**
 * @file   bsp.h
 * @brief  板级驱动接口
 */
#ifndef _BSP_H_
#define _BSP_H_

#define USE_FreeRTOS 0 /* 0 使用裸机，1 引入 FreeRTOS 接口 */

/* 可选的 FreeRTOS 接口，当前裸机构建不包含这些头文件。 */
#if USE_FreeRTOS == 1
#include "FreeRTOS.h"
#include "task.h"
#include "event_groups.h"
#include "queue.h"
#include "semphr.h"
#define DISABLE_INT() taskENTER_CRITICAL() /* 进入任务临界区 */
#define ENABLE_INT() taskEXIT_CRITICAL()   /* 退出任务临界区 */
#else
#define DISABLE_INT() __set_PRIMASK(1) /* 禁止全局中断 */
#define ENABLE_INT() __set_PRIMASK(0)  /* 使能全局中断 */
#endif

#include "main.h"

/* 包含标准库头文件 */
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>

#ifndef TRUE
#define TRUE 1
#endif

#ifndef FALSE
#define FALSE 0
#endif

/* 板级外设接口。电流采样和编码器反馈在控制中断中读取。 */
#include "bsp_led.h"
#include "bsp_usart.h"
#include "bsp_spi_mt6701.h"
#include "bsp_key.h"
#include "bsp_adc.h"
#include "bsp_pwm.h"
#include "bsp_encoder.h"
#include "bsp_spi_lan9252.h"

/* EtherCAT 从站应用层与单轴伺服控制入口。 */
#include "cia402appl.h"
#include "axis_board.h"

/* 通过调试串口输出板卡与固件版本。 */
void PrintfLogo(void);
#endif
