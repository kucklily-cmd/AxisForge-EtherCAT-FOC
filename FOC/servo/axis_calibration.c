/**
 * @file    axis_calibration.c
 * @brief   编码器双向扫角标定
 */
#include "axis_calibration.h"
#include <math.h>
#include <string.h>

#define RAMP_TICKS (AXIS_HZ / 4u)
#define POINT_TICKS (AXIS_HZ / 10u)
#define MEAN_TICKS 128u
#define TIMEOUT_TICKS (4u * AXIS_HZ)
#define STEP_RAD (ENC_TAU / CAL_SEGMENTS)

/**
 * @brief  准备新一轮编码器标定。
 * @param[in,out] cal  指向标定状态
 * @note   清除旧数据并进入电压爬升阶段。
 */
void calibration_begin(EncoderCalibration *cal)
{
    memset(cal, 0, sizeof(*cal));
    cal->stage = CAL_RAMP;
}

/**
 * @brief  中止编码器标定。
 * @param[in,out] cal  当前状态
 * @param[in] reason  中止原因
 * @note   记录失败原因并将标定电压归零。
 */
void calibration_abort(EncoderCalibration *cal, EncoderStatus reason)
{
    cal->reason = reason;
    cal->voltage_v = 0;
    cal->stage = CAL_FAILED;
}

/**
 * @brief  推进一个载波周期的正反向扫角和采样。
 * @param[in,out] cal  标定状态
 * @param[in] config  配置
 * @param[in] sample  采样
 * @param[in] interlock  联锁结果
 * @note   更新定子电压矢量和采样点，完成后进入待拟合状态。
 * @note   输入是未按方向翻转的传感器计数和未经低通的三相电流。
 *       输出为定子 d 轴矢量指令。每点前半段匀速移动，后半段等待转子稳定。
 */
void calibration_tick(EncoderCalibration *cal, const AxisConfig *config, AxisSample sample,
                      EncoderStatus interlock)
{
    const EncoderParams *params = &config->p.encoder;
    if (cal->stage < CAL_RAMP || cal->stage > CAL_REVERSE)
    {
        return;
    }
    if (interlock != ENC_OK)
    {
        calibration_abort(cal, interlock);
        return;
    }
    if (sample.valid != ENC_OK)
    {
        calibration_abort(cal, sample.valid);
        return;
    }
    if (sample.count >= AXIS_COUNTS)
    {
        calibration_abort(cal, ENC_JUMP);
        return;
    }
    if (++cal->elapsed > TIMEOUT_TICKS)
    {
        calibration_abort(cal, ENC_TIMEOUT);
        return;
    }
    float limit = config->p.current_a;
    if (!(fabsf(sample.ia) <= limit && fabsf(sample.ib) <= limit && fabsf(sample.ic) <= limit))
    {
        calibration_abort(cal, ENC_CURRENT);
        return;
    }
    float count = encoder_correct(params, sample.count);
    if (cal->elapsed == 1)
    {
        cal->start_count = cal->previous = cal->unwrapped = count;
    }
    float delta = count - cal->previous;
    cal->previous = count;
    if (delta > AXIS_COUNTS / 2)
    {
        delta -= AXIS_COUNTS;
    }
    if (delta < -AXIS_COUNTS / 2)
    {
        delta += AXIS_COUNTS;
    }
    cal->unwrapped += delta;
    if (fabsf(delta) > params->jump ||
        fabsf(cal->unwrapped - cal->start_count) * params->poles > 1.75f * AXIS_COUNTS)
    {
        calibration_abort(cal, ENC_JUMP);
        return;
    }

    ++cal->tick;
    if (cal->stage == CAL_RAMP)
    {
        cal->voltage_v = params->cal_v * ((float)cal->tick / RAMP_TICKS);
        if (cal->tick >= RAMP_TICKS)
        {
            cal->tick = 0;
            cal->stage = CAL_FORWARD;
        }
        return;
    }
    int forward = cal->stage == CAL_FORWARD;
    float command = (float)cal->point;
    if (cal->tick < POINT_TICKS / 2 && (forward ? cal->point > 0 : cal->point < CAL_SEGMENTS))
    {
        command += (forward ? -1 : 1) * (1 - cal->tick * (2.0f / POINT_TICKS));
    }
    cal->command_rad = command * STEP_RAD;
    /* 只用末段 128 拍计算均值和波动，避开移动和等待稳定阶段。 */
    if (cal->tick <= POINT_TICKS - MEAN_TICKS)
    {
        return;
    }
    if (cal->tick == POINT_TICKS - MEAN_TICKS + 1)
    {
        cal->sum = 0;
        cal->low = cal->high = cal->unwrapped;
    }
    cal->sum += cal->unwrapped;
    if (cal->unwrapped < cal->low)
    {
        cal->low = cal->unwrapped;
    }
    if (cal->unwrapped > cal->high)
    {
        cal->high = cal->unwrapped;
    }
    if (cal->tick < POINT_TICKS)
    {
        return;
    }
    if ((cal->high - cal->low) * ENC_RAD * params->poles > params->cal_error)
    {
        calibration_abort(cal, ENC_QUALITY);
        return;
    }
    cal->tick = 0;
    float *sweep = forward ? cal->forward : cal->reverse;
    sweep[cal->point] = cal->sum / MEAN_TICKS;
    if (forward && cal->point == CAL_SEGMENTS)
    {
        cal->stage = CAL_REVERSE;
    }
    else if (!forward && !cal->point)
    {
        cal->voltage_v = 0;
        cal->stage = CAL_FIT;
    }
    else
    {
        cal->point += forward ? 1 : -1;
    }
}

/**
 * @brief  在关断输出后拟合方向与电角度偏置。
 * @param[in,out] cal  双向采样结果
 * @param[in,out] draft  提供极对数和误差门限
 * @return 通过检查时更新编码器草稿并返回 1，否则返回 0。
 * @note   对展开轨迹拟合斜率和截距。用非折返残差拒绝滑极和错误圈数。
 *       正反向同一指令的差值用于评估重复性，不能代替外部绝对精度检验。
 */
int calibration_fit(EncoderCalibration *cal, EncoderParams *draft)
{
    if (cal->stage != CAL_FIT)
    {
        return 0;
    }
    float forward = cal->forward[CAL_SEGMENTS] - cal->forward[0];
    /* 反向扫描按目标点编号存放，仍用末点减首点，两个跨度应同号。 */
    float reverse = cal->reverse[CAL_SEGMENTS] - cal->reverse[0];
    if (!(forward * reverse > 0))
    {
        goto fail;
    }
    cal->direction = forward > 0 ? 1 : -1;
    cal->inferred_poles = 2 * AXIS_COUNTS / fabsf(forward + reverse);
    if (!(fabsf(cal->inferred_poles - draft->poles) < 0.5f))
    {
        goto fail;
    }
    float scale = cal->direction * draft->poles * ENC_RAD;
    float mean = 0, squares = 0;
    for (int i = 0; i <= CAL_SEGMENTS; ++i)
    {
        mean += 0.5f * scale * (cal->forward[i] + cal->reverse[i]) - i * STEP_RAD;
    }
    mean /= CAL_SEGMENTS + 1;
    for (int i = 0; i <= CAL_SEGMENTS; ++i)
    {
        float a = scale * cal->forward[i] - i * STEP_RAD - mean;
        float b = scale * cal->reverse[i] - i * STEP_RAD - mean;
        if (!axis_finite(a) || !axis_finite(b))
        {
            goto fail;
        }
        cal->peak = fmaxf(cal->peak, fmaxf(fabsf(a), fabsf(b)));
        cal->repeat = fmaxf(cal->repeat, fabsf(a - b));
        squares += a * a + b * b;
    }
    cal->rms = sqrtf(squares / (2 * (CAL_SEGMENTS + 1)));
    if (cal->peak > draft->cal_error || cal->repeat > draft->cal_error)
    {
        goto fail;
    }
    cal->offset_rad = encoder_wrap(mean);
    draft->direction = cal->direction;
    draft->electric_zero = cal->offset_rad;
    draft->residual = cal->peak;
    draft->repeat_error = cal->repeat;
    draft->calibrated = 1;
    draft->index_valid = draft->motor_valid = 0;
    draft->motor_zero = draft->joint_index = draft->user_zero = 0;
    cal->stage = CAL_READY;
    return 1;
fail:
    calibration_abort(cal, ENC_QUALITY);
    return 0;
}
