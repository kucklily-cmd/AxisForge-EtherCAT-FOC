/**
 * @file   bsp_pwm.h
 * @brief  三相 PWM 输出与采样时基
 */
#ifndef _BSP_PWM_CURR_H_
#define _BSP_PWM_CURR_H_

#include "tim.h"

#include "axis_control.h"

/**
 * @brief  将三相参考电压换算为 TIM1 比较值。
 * @param[in] phase  三相电压
 * @param[in] bus_v  当拍母线电压（V）
 * @note   写入 CCR1～3，母线无效时写入中点。
 * @note   调制使用同拍母线电压，写入相比较值不影响独立的 CH4 触发。
 */
static inline void bsp_pwm_write(AxisVoltage phase, float bus_v)
{
    float scale = bus_v > 0 ? HALF_PWM_PERIOD_CYCLES / bus_v : 0;
    htim1.Instance->CCR1 = axis_compare(phase.u, scale, HALF_PWM_PERIOD_CYCLES);
    htim1.Instance->CCR2 = axis_compare(phase.v, scale, HALF_PWM_PERIOD_CYCLES);
    htim1.Instance->CCR3 = axis_compare(phase.w, scale, HALF_PWM_PERIOD_CYCLES);
}

/* 默认不接入任何未确认的 BKIN、COMP 或驱动器 nFAULT。 */
#if AXIS_USE_HW_TRIP
void axis_hw_trip_init(void);
int axis_hw_trip_asserted(void);
#endif

/* 初始化只启用采样时基。三相门控由 switch_on 和 switch_off 单独管理。 */
void bsp_pwm_init(void);
void bsp_pwm_switch_on(void);
void bsp_pwm_switch_off(void);
uint8_t bsp_pwm_is_enable(void);
#endif
