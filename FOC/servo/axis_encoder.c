/**
 * @file    axis_encoder.c
 * @brief   MT6701 帧校验、多圈位置与速度估计
 */
#include "axis_encoder.h"
#include <math.h>

/**
 * @brief  校验 MT6701 串行帧和磁场状态。
 * @param[in] frame   24 位原始帧
 * @param[out] count  校验成功后写入的 14 位单圈计数
 * @return 帧状态，仅成功时写入 14 位角度 count。
 * @note   MT6701 SSI 帧按位解析，避免编译器的位域排列差异。
 *       输入为 24 位原始帧，错误时保留上次有效位置。
 */
EncoderStatus encoder_decode(uint32_t frame, uint16_t *count)
{
    if (frame >= 0xffffffu)
    {
        return ENC_OFFLINE;
    }
    unsigned crc = 0;
    for (int bit = 23; bit >= 6; --bit)
    {
        unsigned feedback = (crc >> 5) ^ ((frame >> bit) & 1u);
        crc = ((crc << 1) & 63u) ^ (feedback ? 3u : 0u);
    }
    if (crc != (frame & 63u))
    {
        return ENC_CRC;
    }
    if (frame & (8u << 6))
    {
        return ENC_TRACK_LOST;
    }
    if (frame & (3u << 6))
    {
        return ENC_FIELD;
    }
    *count = (uint16_t)(frame >> 10);
    return ENC_OK;
}

/**
 * @brief  把有界角度归一到一圈内。
 * @param[in] radians  待处理角度（rad）
 * @return  [0, 2π) 内的角度。
 * @note   输入限定在可用整数表示的圈数内，一次截断即可去掉整圈。
 */
float encoder_wrap(float radians)
{
    radians -= (int)(radians / ENC_TAU) * ENC_TAU;
    if (radians < 0)
    {
        radians += ENC_TAU;
    }
    return radians >= ENC_TAU ? 0 : radians;
}

/**
 * @brief  求带符号的最短角差。
 * @param[in] radians  两角之差（rad）
 * @return  [-π, π) 内的角差。
 */
float encoder_arc(float radians)
{
    return encoder_wrap(radians + ENC_TAU / 2) - ENC_TAU / 2;
}

/**
 * @brief  按单圈误差表插值修正编码器计数。
 * @param[in] params  编码器参数
 * @param[in] raw  单圈原始计数
 * @return 带小数的计数，禁用查表时原样返回。
 * @note   插值在原始传感器坐标系中计算，最后一段回到表首。
 */
float encoder_correct(const EncoderParams *params, uint16_t raw)
{
    if (!params->lut_on)
    {
        return raw;
    }
    const unsigned width = AXIS_COUNTS / ENCODER_LUT_SIZE;
    unsigned bin = raw / width;
    float fraction = (raw % width) * (1.0f / width);
    float start = params->lut[bin];
    return raw + start + fraction * (params->lut[(bin + 1u) % ENCODER_LUT_SIZE] - start);
}

/**
 * @brief  消除跨越单圈零点产生的整圈跳变。
 * @param[in] delta  相邻读数之差（计数）
 * @return 带符号的最短计数差。
 */
static float shortest(float delta)
{
    if (delta > AXIS_COUNTS / 2)
    {
        delta -= AXIS_COUNTS;
    }
    if (delta < -AXIS_COUNTS / 2)
    {
        delta += AXIS_COUNTS;
    }
    return delta;
}

/**
 * @brief  拒绝异常测量并按严重程度决定是否锁存。
 * @param[in,out] state  反馈状态
 * @param[in] params  编码器参数
 * @param[in] cause  异常原因
 * @return 更新丢帧与锁定状态，返回 0 表示本拍无效。
 */
static int reject(EncoderState *state, const EncoderParams *params, EncoderStatus cause)
{
    state->status = cause;
    ++state->rejected;
    state->locked = 0;
    state->unlock_ticks = state->lock_ticks = 0;
    if (state->misses < 8)
    {
        ++state->misses;
    }
    const int immediate = cause == ENC_TRACK_LOST || cause == ENC_OVERSPEED || cause == ENC_FROZEN ||
                          cause == ENC_DEADLINE;
    if (state->misses >= params->bad_limit || immediate)
    {
        if (!state->trip)
        {
            state->trip = cause == ENC_OFFLINE ? ENC_LINK : cause;
        }
        state->homed = state->initialized = 0;
        state->window_rpm = 0;
        state->window_length = state->window_index = 0;
        state->window_sum = state->pll_step = state->velocity_rad_s = 0;
        state->velocity_rpm = state->electrical_rad_s = state->acceleration_rad_s2 = 0;
    }
    return 0;
}

/**
 * @brief  按相位残差校正二阶机械锁相环。
 * @param[in,out] state  反馈状态
 * @param[in] config  配置
 * @param[in] ticks  距上次有效帧的拍数
 * @note   更新相位、每拍计数增量和锁定判据。
 * @note   每个有效载波更新一次二阶机械 PLL，内部单位为计数和计数/拍。
 *       短缺帧仅延长预测时间；长缺帧丢失多圈可信度，要求重新回零。
 */
static void update_pll(EncoderState *state, const AxisConfig *config, unsigned ticks)
{
    const EncoderParams *params = &config->p.encoder;
    float phase = state->pll_phase + ticks * state->pll_step;
    float error = shortest(state->corrected_count - phase);
    state->innovation_rad = error * ENC_RAD;
    float step = state->pll_step + config->pll_speed_gain * error;
    const float limit = 12000.0f * AXIS_COUNTS / (60.0f * AXIS_HZ);
    state->pll_step = step > limit ? limit : (step < -limit ? -limit : step);
    phase += config->pll_phase_gain * error;
    if (phase >= AXIS_COUNTS)
    {
        phase -= AXIS_COUNTS;
    }
    if (phase < 0)
    {
        phase += AXIS_COUNTS;
    }
    state->pll_phase = phase;
    /* 连续创新量越界才判失锁。首次越界立即禁止角度外推。 */
    if (fabsf(state->innovation_rad) > params->unlock_rad)
    {
        state->lock_ticks = 0;
        if (++state->unlock_ticks >= 8)
        {
            ++state->unlocks;
            state->locked = 0;
            state->pll_phase = state->corrected_count;
            state->pll_step = state->window_rpm * (AXIS_COUNTS / (60.0f * AXIS_HZ));
            state->unlock_ticks = 0;
            state->status = ENC_PLL;
        }
    }
    else
    {
        state->unlock_ticks = 0;
        if (state->lock_ticks < 64)
        {
            ++state->lock_ticks;
        }
        state->locked = state->lock_ticks >= 64;
    }
}

/**
 * @brief  更新滑窗测速，并在锁相后按配置选择速度来源。
 * @param[in,out] state  状态
 * @param[in] config  配置
 * @param[in] delta  计数增量
 * @param[in] ticks  跨越拍数
 * @note   更新机械速度、电角速度和预测用加速度。
 */
static void estimate(EncoderState *state, const AxisConfig *config, float delta, unsigned ticks)
{
    const EncoderParams *params = &config->p.encoder;
    unsigned index = state->window_index;
    if (state->window_length == ENC_WINDOW)
    {
        state->window_sum -= state->delta[index];
    }
    else
    {
        ++state->window_length;
    }
    /* 跨过短缺帧时先除以实际间隔拍数，避免将多拍位移误作单拍速度。 */
    state->delta[index] = delta / ticks;
    state->window_sum += state->delta[index];
    state->window_index = (index + 1) % ENC_WINDOW;
    state->window_rpm = state->window_sum * (60.0f * AXIS_HZ / AXIS_COUNTS) / state->window_length;

    /* 窗口始终用于超速检查。默认只算窗口，启用 PLL 后从当前角重新捕获。 */
    if (config->p.pll_on)
    {
        update_pll(state, config, ticks);
    }
    else
    {
        state->pll_phase = state->corrected_count;
        state->pll_step = state->innovation_rad = 0;
        state->lock_ticks = state->unlock_ticks = state->locked = 0;
    }
    float velocity = config->p.pll_on && state->locked ? state->pll_step * config->speed_to_rad_s
                                                       : state->window_rpm * (ENC_TAU / 60);
    if (params->prediction == 2 && state->locked && velocity * state->velocity_rad_s > 0)
    {
        float acceleration = (velocity - state->velocity_rad_s) * AXIS_HZ / ticks;
        state->acceleration_rad_s2 += 0.02f * (acceleration - state->acceleration_rad_s2);
    }
    else
    {
        state->acceleration_rad_s2 = 0;
    }
    state->velocity_rad_s = velocity;
    state->velocity_rpm = velocity * (60 / ENC_TAU);
    state->electrical_rad_s = velocity * params->poles;
}

/**
 * @brief  展开多圈位置并计算本拍速度和电角度。
 * @param[in,out] state  状态
 * @param[in] config  配置
 * @param[in] raw  单圈计数
 * @param[in] status  帧状态
 * @param[in] motion_expected  预期运动
 * @return 接受本帧返回 1，拒绝返回 0，故障锁存另查 trip。
 */
int encoder_step(EncoderState *state, const AxisConfig *config, uint16_t raw, EncoderStatus status,
                 int motion_expected)
{
    const EncoderParams *params = &config->p.encoder;
    if (status != ENC_OK || raw >= AXIS_COUNTS)
    {
        return reject(state, params, status == ENC_OK ? ENC_JUMP : status);
    }
    const unsigned ticks = 1u + state->misses;
    float corrected = encoder_correct(params, raw);
    float fraction = (corrected - raw) * params->direction;
    corrected *= params->direction;
    if (corrected < -AXIS_COUNTS)
    {
        corrected += 2 * AXIS_COUNTS;
    }
    else if (corrected < 0)
    {
        corrected += AXIS_COUNTS;
    }
    if (corrected >= AXIS_COUNTS)
    {
        corrected -= AXIS_COUNTS;
    }
    float delta = 0;
    if (state->initialized)
    {
        delta = shortest(corrected - state->corrected_count);
        if (fabsf(delta) > params->jump * ticks || fabsf(delta) >= AXIS_COUNTS / 2)
        {
            return reject(state, params, ENC_JUMP);
        }
        if (raw == state->raw_count && motion_expected)
        {
            if (++state->unchanged_ticks >= params->freeze_ms * (AXIS_HZ / 1000))
            {
                return reject(state, params, ENC_FROZEN);
            }
        }
        else
        {
            state->unchanged_ticks = 0;
        }
        /* 多圈位置只累加带方向的整数计数，查表小数项在最后相对回零点补回，避免逐拍浮点累积。 */
        int raw_delta = (int)raw - state->raw_count;
        if (raw_delta > AXIS_COUNTS / 2)
        {
            raw_delta -= AXIS_COUNTS;
        }
        if (raw_delta < -AXIS_COUNTS / 2)
        {
            raw_delta += AXIS_COUNTS;
        }
        state->position_counts += raw_delta * (int)params->direction;
    }
    else
    {
        state->initialized = 1;
        state->pll_phase = corrected;
        state->position_counts = state->home_counts = 0;
        state->home_fraction = fraction;
        state->unchanged_ticks = 0;
    }
    state->raw_count = raw;
    state->correction = fraction;
    state->corrected_count = corrected;
    state->status = ENC_OK;
    state->misses = 0;
    estimate(state, config, delta, ticks);
    if (state->window_length >= 8 && fabsf(state->window_rpm) > params->overspeed)
    {
        return reject(state, params, ENC_OVERSPEED);
    }
    state->mechanical_rad = encoder_wrap(corrected * ENC_RAD - params->motor_zero);
    /* 先对整数部分取模，避免高极对数下大角度减法的精度损失。 */
    unsigned phase =
        (unsigned)((int)raw * (int)params->direction * (int)params->poles) & (AXIS_COUNTS - 1u);
    state->electrical_rad =
        encoder_wrap((phase + fraction * params->poles) * ENC_RAD - params->electric_zero);
    state->motor_position_rad =
        ((float)(state->position_counts - state->home_counts) + fraction - state->home_fraction) *
        ENC_RAD;
    state->joint_rad = params->output_sign * state->motor_position_rad / params->ratio;
    state->user_rad = state->joint_rad - params->user_zero;
    encoder_predict(state, config);
    return 1;
}

/**
 * @brief  核对工装原点并建立本次上电的多圈基准。
 * @param[in,out] state  当前反馈
 * @param[in] params  已标定参数
 * @return 成功时保存计数基准并返回 1，条件不足返回 0。
 * @note   只有外部工装确认在同一物理原点时调用，单圈读数相符只是必要条件。
 */
int encoder_home(EncoderState *state, const EncoderParams *params)
{
    if (!state->initialized || state->status != ENC_OK || state->trip)
    {
        return 0;
    }
    if (!params->calibrated || !params->index_valid)
    {
        return 0;
    }
    if (fabsf(encoder_arc(state->corrected_count * ENC_RAD - params->joint_index)) > params->home_tol)
    {
        return 0;
    }
    state->home_counts = state->position_counts;
    state->home_fraction = state->correction;
    state->motor_position_rad = state->joint_rad = 0;
    state->user_rad = -params->user_zero;
    state->homed = 1;
    return 1;
}
