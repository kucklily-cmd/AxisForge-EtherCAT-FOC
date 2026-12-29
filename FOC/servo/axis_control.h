/**
 * @file axis_control.h
 * @brief 电流、速度和位置控制。
 */
#ifndef AXIS_CONTROL_H
#define AXIS_CONTROL_H

#include "axis_encoder.h"

enum
{
    AXIS_MANUAL,
    AXIS_TORQUE,
    AXIS_SPEED,
    AXIS_POSITION
};

/* 本拍指令。手动、转矩、速度、位置模式分别使用 vq、torque_nm、rpm、degrees。 */
typedef struct
{
    float vq, torque_nm, rpm, degrees;
    uint8_t mode, enabled;
    /* 速度与转矩偏置在限幅前合并，torque_cap_nm 大于 0 时额外限制转矩。 */
    float bias_rpm, bias_nm, torque_cap_nm;
    /* 保护模块下发的 q 轴与总电流上限（A），仅 supervised 置位时生效。 */
    float iq_cap, current_cap;
    uint8_t supervised;
} AxisCommand;

/* 一次注入转换对应的三相电流、母线电压与随后读取的编码器帧。 */
typedef struct
{
    float ia, ib, ic; /* 三相瞬时电流（A） */
    uint16_t count;   /* MT6701 原始单圈计数。 */
    EncoderStatus valid;
    float bus_v; /* 同拍校准母线电压，0 表示未取得有效注入样本 */
} AxisSample;

/* 注入公共偏移后的三相调制电压（V），由板级换算为占空比。 */
typedef struct
{
    float u, v, w;
} AxisVoltage;

/* 单个调节器跨拍保存的积分、上次误差、上次反馈及滤波后的微分项。 */
typedef struct
{
    float integral, previous_error, previous_measurement, derivative;
    uint8_t initialized;
} AxisPid;

/* 串级调节器的内部状态。外环仅在分频到期时更新，其余拍沿用保持值。 */
typedef struct
{
    AxisPid d, q, speed, position;
    /* 位置环输出（rpm）、去偏后的速度环输出（A），以及计算差分所需的历史量。 */
    float target_rpm, target_iq, prior_rpm, prior_degrees, prior_omega;
    /* 负载估计（N·m）、扰动补偿与模型前馈（A），以及当前速度周期内的 Iq 累加值。 */
    float load_nm, dob_a, ff_a, iq_sum;
    uint16_t iq_samples;
    uint8_t first_position, first_speed;
} AxisLoops;

/* 单轴实时状态。电流环、外环和编码器更新共用同一份反馈。 */
typedef struct
{
    AxisLoops loops;
    AxisHistory current_lp[3], current_notch[3];
    AxisVoltage volts;
    float ia, ib, ic, id, iq, vd, vq;
    EncoderState encoder;
    /* 外环反馈与本拍最终 Iq 给定（A），后者已叠加偏置并受降额约束。 */
    float rpm, position_deg, applied_iq;
    uint32_t speed_updates, position_updates;
    /* 自上次外环更新后经过的电流环拍数。 */
    uint16_t speed_ticks, position_ticks;
    uint8_t last_mode, active, aligned, fault;
} AxisState;

/**
 * 功能：根据当拍母线计算可用电压矢量幅值。
 * 输入：cfg 为生效配置，bus_v 为未滤波的母线电压（V）。
 * 输出：返回电压圆半径（V），母线无效或越界时返回 0。
 */
static inline float axis_voltage_limit(const AxisConfig *cfg, float bus_v)
{
    if (!(bus_v > cfg->p.protect.uv && bus_v < cfg->p.protect.ov))
    {
        return 0;
    }
    float available = bus_v * 0.577350269f;
    return available < cfg->v_limit ? available : cfg->v_limit;
}

/**
 * 功能：将单相参考电压转换成定时器比较值。
 * 输入：voltage 为相电压（V），counts_per_volt 为每伏计数，period 为计数上限。
 * 输出：返回 0 到 period 之间的比较值。
 * 说明：相电压已注入公共偏移，归一化斜率由调用者每拍只计算一次。
 */
static inline uint32_t axis_compare(float voltage, float counts_per_volt, uint32_t period)
{
    float value = 0.5f * period + voltage * counts_per_volt;
    if (value >= period)
    {
        return period;
    }
    return value > 0 ? (uint32_t)value : 0u;
}

/* 一次注入序列推进一次控制。输出门控由板级负责。 */
int axis_feedback(AxisState *state, const AxisConfig *config, AxisCommand cmd, AxisSample sample);
void axis_drive(AxisState *state, const AxisConfig *config, AxisCommand cmd, AxisSample sample);
void axis_tick(AxisState *s, const AxisConfig *c, AxisCommand cmd, AxisSample sample);
void axis_reconfigure(AxisState *s);
AxisVoltage axis_modulate(float radians, float vd, float vq);
#endif
