/**
 * @file axis_params.h
 * @brief 参数表与实时系数预计算。
 */
#ifndef AXIS_PARAMS_H
#define AXIS_PARAMS_H

#include <stdint.h>
#include "axis_sense.h"

/* 持久化字段统一为单精度浮点数。更改布局或单位需升级版本号。 */
#define AXIS_SCHEMA 5u
#define AXIS_HZ 20000u
#define AXIS_COUNTS 16384
#define AXIS_BUS_V 12.0f
#define AXIS_POLE_PAIRS 7u
#define AXIS_D2208 1u
#define AXIS_D4006 2u

/* 连续 PID 增益、微分低通截止频率（Hz）及积分项限幅。 */
typedef struct
{
    float kp, ki, kd, d_hz, i_limit;
} AxisGains;

#define ENCODER_LUT_SIZE 32u

/* 编码器参数。注释首项为参数编号，角度用弧度，时间偏移用微秒。 */
typedef struct
{
    float bits;                  /* 600 单圈分辨率（位） */
    float direction;             /* 601 编码器计数方向（±1） */
    float poles;                 /* 602 极对数 */
    float ratio;                 /* 603 减速比 */
    float output_sign;           /* 604 输出轴方向（±1） */
    float motor_zero;            /* 605 电机机械零位（rad） */
    float electric_zero;         /* 606 电角度零位（rad） */
    float joint_index;           /* 607 关节原点对应的电机单圈角（rad） */
    float user_zero;             /* 608 用户坐标零偏（rad） */
    float calibrated;            /* 609 电角度标定有效标志 */
    float residual;              /* 610 标定残差（rad） */
    float repeat_error;          /* 611 正反向重复性误差（rad） */
    float index_valid;           /* 612 关节原点标记有效 */
    float motor_valid;           /* 613 机械零位有效 */
    float lut_on;                /* 614 启用单圈修正表 */
    float sensor_us;             /* 615 传感器延迟（μs） */
    float read_skew_us;          /* 616 读帧相对采样的时间偏移（μs） */
    float pwm_us;                /* 617 PWM 生效延迟（μs） */
    float phase_limit;           /* 618 最大电角度补偿（rad） */
    float prediction;            /* 619 预测阶数，0 表示关闭 */
    float overspeed;             /* 620 超速阈值（rpm） */
    float jump;                  /* 621 单拍最大计数变化 */
    float bad_limit;             /* 622 连续坏帧门限（帧） */
    float freeze_ms;             /* 623 冻结判定时间（ms） */
    float unlock_rad;            /* 624 锁相残差门限（rad） */
    float cal_v;                 /* 625 标定励磁电压（V） */
    float cal_error;             /* 626 标定允许误差（rad） */
    float filter_us;             /* 627 电流滤波等效延迟（μs） */
    float home_tol;              /* 628 回零允许角差（rad） */
    float speed_cutoff;          /* 629 速度反馈低通截止频率（Hz） */
    float lut[ENCODER_LUT_SIZE]; /* 以原始计数为单位的周期性修正表。 */
} EncoderParams;

/* 两路热敏独立，所有阈值均须按实板确认。 */
typedef struct
{
    /* 25 ℃ 阻值、温度系数、分压电阻、高侧接法、温度修正、滤波时间及可信范围。 */
    float r25, beta, series, high_side, offset, tau_ms, min_c, max_c;
    /* 预警、开始降额、停机、恢复、迟滞（℃）和持续确认时间（ms）。 */
    float warn_c, reduce_c, stop_c, recover_c, hyst_c, confirm_ms;
} AxisNtcParams;

/* 物理保护、堵转和健康检查门限，时间后缀 ms 表示毫秒，ticks 表示采样拍数。 */
typedef struct
{
    /* 温度采样与过期时间、限流恢复斜率、持续/峰值/瞬时跳闸电流与峰值允许时间。 */
    float sample_ms, stale_ms, rise_s, continuous_a, peak_a, trip_a, peak_ms;
    float heat_ms, cool_ms, heat_reset, stall_ref, stall_speed, stall_deg;
    /* 堵转电流比例与持续时间、母线欠压和过压及迟滞（V）、三相和阈值（A）及确认拍数。 */
    float stall_ratio, stall_ms, uv, ov, bus_hyst, sum_a, sum_ticks;
    float reset_ms, health_ms, late_limit, zero_tol;
} AxisProtectionParams;

/* 持久化参数原始布局。只保存设定值，离散系数在应用时重算。 */
typedef struct
{
    AxisGains d, q, speed, position;
    float speed_hz, position_hz;
    /* 总电流限值（A）、位置环输出上限和最高转速（rpm）、d 轴给定（A）。 */
    float current_a, position_rpm, max_rpm, id_a;
    float current_tau_ms, speed_tau_ms, position_tau_ms;
    /* 转矩常数（N·m/A）、两轴电感（H）、磁链（Wb）、转动惯量及黏性摩擦系数。 */
    float kt, ld, lq, flux, inertia, friction;
    /* 锁相环使能、带宽参数（Hz）和阻尼比。 */
    float pll_on, pll_hz, pll_damping;
    /* 电流解耦、位置与速度前馈系数，以及速度前馈电流上限（A）。 */
    float dq_ff, position_ff, speed_ff, ff_limit_a;
    /* 扰动观测器使能、低通截止频率（Hz）、补偿增益与电流上限（A）。 */
    float dob_on, dob_hz, dob_gain, dob_limit_a;
    /* 定子电阻（Ω）与三相电流、母线电压的无量纲增益修正。 */
    float rs, ia_gain, ib_gain, ic_gain, bus_gain;
    float current_lp_hz, bus_lp_hz, current_notch_hz, bus_notch_hz, notch_q;
    EncoderParams encoder; /* 版本 2 的数据到该字段之前结束。 */
    /* 版本 4 追加通信参数，保留已有编码器字段偏移。 */
    /* PDO 周期、超时、强制 DC、插值开关及额定转矩（mN·m）。 */
    float cycle_us, timeout_ms, require_dc, interpolate, rated_mnm;
    /* 额定电流、效率、转矩上限（千分比）、加减速与快停斜率、转矩变化率。 */
    float rated_ma, efficiency, torque_limit, accel, decel, quick_decel, torque_slew;
    /* 跟随误差、使能位置差、同步容差、停机和跟随超时、单帧位置差与原点偏置。 */
    float follow_deg, enable_deg, jitter_us, stop_ms, following_ms, step_deg, home_deg;
    AxisNtcParams ntc[2]; /* 版本 5 仅追加，旧版参数保持原始偏移 */
    AxisProtectionParams protect;
} AxisParams;

/* 字段表按 id 排序，offset 为相对 AxisParams 首地址的字节偏移，min 和 max 为取值边界。 */
typedef struct
{
    uint16_t id, offset;
    float min, max;
} AxisField;

/* 实时 PID 系数。half_ki_dt 已包含半个采样周期，d_keep 和 d_scale 用于测量微分滤波。 */
typedef struct
{
    float kp, half_ki_dt, d_keep, d_scale, i_limit;
} AxisPidCoeffs;

/* 通过整组校验后的运行配置，随参数副本一次发布给控制中断。 */
typedef struct
{
    AxisParams p;
    AxisPidCoeffs d, q, speed, position;
    uint16_t speed_div, position_div;
    float v_limit, iq_limit, align_v;
    float current_alpha, speed_alpha, position_alpha, dob_alpha;
    /* PLL 相位和速度校正增益，以及将转矩换算为电流的转矩常数倒数。 */
    float pll_phase_gain, pll_speed_gain, inv_kt;
    /* 从编码器测量时刻到采样和电压生效时刻的偏移，以及计数/拍到 rad/s 的换算系数。 */
    float sensor_to_current_s, sensor_to_pwm_s, speed_to_rad_s;
    /* 一个 PDO 周期及通信超时分别对应的电流环拍数。 */
    uint16_t cycle_ticks, timeout_ticks;
    /* 主站每千分之一额定转矩对应的电机轴转矩（N·m）。 */
    float torque_per_unit;
    AxisFilters filters;
} AxisConfig;

/* 参数与工装操作的返回码。异步标定还需等待窗口完成并检查最终结果。 */
typedef enum
{
    AXIS_OK,
    AXIS_UNKNOWN_ID,
    AXIS_RANGE,
    AXIS_RATE,
    AXIS_MODEL,
    AXIS_LIMIT,
    AXIS_BUSY,
    AXIS_STORAGE,
    AXIS_CONTEXT,
    AXIS_BAD_OP,
    AXIS_UNSTABLE,
    AXIS_REFERENCE,
    AXIS_TIMEOUT
} AxisResult;

extern const AxisField axis_fields[];
extern const unsigned axis_field_count;
void axis_defaults(AxisParams *p, unsigned motor);
AxisResult axis_get(const AxisParams *p, uint16_t id, float *value);
AxisResult axis_set(AxisParams *p, uint16_t id, float value);
AxisResult axis_prepare(AxisConfig *dst, const AxisParams *p, unsigned motor);
int axis_finite(float x);

#endif
