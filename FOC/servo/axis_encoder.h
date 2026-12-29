/**
 * @file    axis_encoder.h
 * @brief   MT6701 帧校验、多圈位置与速度估计
 */
#ifndef AXIS_ENCODER_H
#define AXIS_ENCODER_H
#include "axis_params.h"

#define ENC_TAU 6.28318530718f
#define ENC_RAD (ENC_TAU / AXIS_COUNTS)
#define ENC_WINDOW 32u

/* 帧校验、跟踪、标定和板级联锁的状态码。只有 ENC_OK 表示本帧正常。 */
typedef enum
{
    ENC_OFFLINE,
    ENC_OK,
    ENC_CRC,
    ENC_FIELD,
    ENC_TRACK_LOST,
    ENC_JUMP,
    ENC_FROZEN,
    ENC_OVERSPEED,
    ENC_PLL,
    ENC_REFERENCE,
    ENC_CONFIG,
    ENC_TIMEOUT,
    ENC_QUALITY,
    ENC_ABORT,
    ENC_CURRENT,
    ENC_DEADLINE,
    ENC_LINK,
    ENC_BUS,
    ENC_ESC
} EncoderStatus;

/* 单个电机端编码器的跟踪状态。关节位置由减速比推算，断电后需重新确认圈数基准。 */
typedef struct
{
    /* 多圈整数计数及回零基准，查表产生的小数修正单独保存。 */
    int64_t position_counts, home_counts;
    float corrected_count, home_fraction, correction, mechanical_rad;
    float motor_position_rad, joint_rad, user_rad;
    /* PLL 相位以计数表示，pll_step 为计数/拍，innovation_rad 为机械角预测残差。 */
    float pll_phase, pll_step, innovation_rad, velocity_rad_s, acceleration_rad_s2;
    /* 实际采用的转速、电角速度、滑窗转速，以及实测、采样时刻、输出时刻的电角度。 */
    float velocity_rpm, electrical_rad_s, window_rpm, electrical_rad, park_rad, inverse_rad;
    /* 循环缓冲保存按间隔拍数折算的增量，滑窗总和随新旧数据替换更新。 */
    float window_sum, delta[ENC_WINDOW];
    uint32_t rejected, unlocks, unchanged_ticks;
    uint16_t raw_count, lock_ticks, unlock_ticks;
    uint8_t initialized, locked, homed, misses, window_index, window_length;
    /* status 描述当前帧，trip 保留触发停机的原因。 */
    EncoderStatus status, trip;
} EncoderState;

EncoderStatus encoder_decode(uint32_t frame, uint16_t *count);
float encoder_correct(const EncoderParams *params, uint16_t raw);
float encoder_wrap(float radians);
float encoder_arc(float radians);
void encoder_predict(EncoderState *state, const AxisConfig *config);
int encoder_step(EncoderState *state, const AxisConfig *config, uint16_t raw, EncoderStatus status,
                 int motion_expected);
int encoder_home(EncoderState *state, const EncoderParams *params);
#endif
