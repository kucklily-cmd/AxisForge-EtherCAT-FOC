/**
 * @file    axis_prediction.c
 * @brief   电角度时序补偿
 */
#include "axis_encoder.h"
#include <math.h>

/**
 * @brief  由机械速度及可选加速度预测电角度变化。
 * @param[in] state  运动状态
 * @param[in] params  预测参数
 * @param[in] seconds  有符号时间差（s）
 * @return 限幅后的电角度增量（rad）。
 * @note   以编码器测量时刻为基准，分别外推至电流等效采样时刻和电压作用中心。
 *       低速、速度反向不一致、失锁或刚恢复时不使用预测。
 */
static float advance(const EncoderState *state, const EncoderParams *params, float seconds)
{
    float delta = state->velocity_rad_s * seconds;
    if (params->prediction == 2)
    {
        /* 加速度修正过大时仅保留速度项，避免噪声主导短时预测。 */
        float extra = 0.5f * state->acceleration_rad_s2 * seconds * seconds;
        if (fabsf(extra) < 0.5f * fabsf(delta))
        {
            delta += extra;
        }
    }
    delta *= params->poles;
    if (delta > params->phase_limit)
    {
        return params->phase_limit;
    }
    if (delta < -params->phase_limit)
    {
        return -params->phase_limit;
    }
    return delta;
}

/**
 * @brief  分别估计电流采样和 PWM 生效时刻的电角度。
 * @param[in,out] state  运动状态
 * @param[in] config  提供两路时间差
 * @note   更新 park_rad 和 inverse_rad，预测不可信时均沿用实测角。
 */
void encoder_predict(EncoderState *state, const AxisConfig *config)
{
    const EncoderParams *params = &config->p.encoder;
    state->park_rad = state->inverse_rad = state->electrical_rad;
    if (!params->prediction || !state->locked || state->trip || state->unlock_ticks)
    {
        return;
    }
    /* 低速或速度方向不一致时沿用实测角。 */
    if (fabsf(state->velocity_rad_s) < 1 || state->velocity_rad_s * state->window_rpm <= 0)
    {
        return;
    }
    state->park_rad =
        encoder_wrap(state->electrical_rad + advance(state, params, config->sensor_to_current_s));
    state->inverse_rad =
        encoder_wrap(state->electrical_rad + advance(state, params, config->sensor_to_pwm_s));
}
