/**
 * @file   bsp_pwm.c
 * @brief  三相 PWM 输出与采样时基
 */
#include "bsp_pwm.h"
#include "axis_board.h"

extern ADC_HandleTypeDef hadc1;
static volatile uint8_t motor_enable_flag;

/**
 * @brief  校准 ADC1 并启动 TIM1 的采样触发通道。
 * @note   CH4 开始触发注入采样，三相互补输出保持关闭。
 */
void bsp_pwm_init(void)
{
    motor_enable_flag = 0;
#if AXIS_USE_HW_TRIP
    axis_hw_trip_init();
#endif
    /* ADC1 硬件自校准与三相电流零偏标定是两个独立步骤。 */
    if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK ||
        HAL_ADCEx_InjectedStart_IT(&hadc1) != HAL_OK)
    {
        Error_Handler();
    }

    /* 预置 50% 占空比，再单独启动采样触发。 */
    htim1.Instance->CCR1 = ((uint32_t)HALF_PWM_PERIOD_CYCLES / (uint32_t)2);
    htim1.Instance->CCR2 = ((uint32_t)HALF_PWM_PERIOD_CYCLES / (uint32_t)2);
    htim1.Instance->CCR3 = ((uint32_t)HALF_PWM_PERIOD_CYCLES / (uint32_t)2);
    HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_3);
    HAL_TIMEx_PWMN_Stop(&htim1, TIM_CHANNEL_1);
    HAL_TIMEx_PWMN_Stop(&htim1, TIM_CHANNEL_2);
    HAL_TIMEx_PWMN_Stop(&htim1, TIM_CHANNEL_3);

    /* 只启用 CH4 触发 ADC，零偏标定期间六路功率输出保持关闭。 */
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);
}

/**
 * @brief  在临界区内检查使能条件并接通三相输出。
 * @note   条件满足时从中点占空比使能六路输出。
 */
void bsp_pwm_switch_on(void)
{
    /* 一次更新 CCER 的六个相输出位，不中断 CH4 的 ADC 触发。 */
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (!motor_enable_flag && axis_pwm_allowed())
    {
        TIM1->CCR1 = TIM1->CCR2 = TIM1->CCR3 = HALF_PWM_PERIOD_CYCLES / 2u;
        TIM1->CCER |= AXIS_PHASES;
        motor_enable_flag = 1;
    }
    __set_PRIMASK(mask);
}

/**
 * @brief  关闭三相互补输出，保留 CH4 采样时基。
 * @note   清除使能标志，三相比较值回到中点。
 */
void bsp_pwm_switch_off(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    TIM1->CCER &= ~AXIS_PHASES;
    motor_enable_flag = 0;
    TIM1->CCR1 = TIM1->CCR2 = TIM1->CCR3 = HALF_PWM_PERIOD_CYCLES / 2u;
    __set_PRIMASK(mask);
}

/**
 * @brief  查询软件记录的功率级使能状态。
 * @return 返回使能标志，硬件寄存器由保护模块另行核对。
 */
uint8_t bsp_pwm_is_enable(void)
{
    return motor_enable_flag;
}
