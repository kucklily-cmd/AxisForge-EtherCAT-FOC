/**
 * @file   bsp_adc.h
 * @brief  ADC2 温度采样与母线电压读取
 */
#ifndef _BSP_ADC_H_
#define _BSP_ADC_H_

#include "adc.h"

/* 按板卡版本选择分流电阻（Ω），直接影响电流换算比例。 */
#if (USER_HW_VERSION < 0x01040000)
#define SHUNT_RESISTENCE (0.020f)
#elif (USER_HW_VERSION >= 0x01040000)
#define SHUNT_RESISTENCE (0.005f)
#endif

#define AMPLIFIER_GAIN (50.0f)
/* 电流采样到实际电流的转换系数，计算公式：(3.3V / 4095 / 采样电阻 / 运放增益) */
#define I_SCALE ((float)((3.3f / 4095.0f) / SHUNT_RESISTENCE / AMPLIFIER_GAIN))
/* 分压比为 2/32，将 ADC 码换算回母线侧电压（V/计数）。 */
#define U_SCALE ((float)((3.3f / 4095.0f) * 32.0f / 2.0f))

/* raw[0] 为电机温度，raw[1] 为驱动板温度。返回 1 时数据和毫秒时间戳才有效。 */
int bsp_adc_temperature_poll(uint16_t raw[2], uint32_t *stamp, int request);
/* 最近一次滤波后的母线电压（V），样本无效时返回 NAN。 */
float bsp_adc_bus_voltage(void);
float bsp_adc_drv_temperature(void);
float bsp_adc_motor_temperature(void);
#endif
