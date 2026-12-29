/**
 * @file axis_board.h
 * @brief 板级伺服调度与参数管理。
 */
#ifndef AXIS_BOARD_H
#define AXIS_BOARD_H

#include "axis_control.h"
#include "axis_network.h"

/* 仅从主循环提交操作。写入先进入草稿，执行 AXIS_APPLY 后控制环才使用新配置。 */
typedef enum
{
    AXIS_IDLE,
    AXIS_READ,
    AXIS_WRITE,
    AXIS_APPLY,
    AXIS_DISCARD,
    AXIS_DEFAULTS,
    AXIS_SAVE,
    AXIS_RELOAD,
    AXIS_READ_DRAFT,
    AXIS_ZERO,
    AXIS_GAIN,
    AXIS_CANCEL,
    AXIS_CAL_START,
    AXIS_CAL_ABORT,
    AXIS_CAL_CLEAR,
    AXIS_MOTOR_ZERO,
    AXIS_JOINT_ZERO,
    AXIS_HOME,
    AXIS_ACK,
    AXIS_USER_ZERO
} AxisOperation;

/* 调试邮箱。先填写 id 和 value，再写 request。主循环回填 result 后将 request 清零。 */
typedef struct
{
    uint16_t id;
    float value;
    uint32_t result, request;
} AxisMailbox;

/* 板级调试量。周期类指标使用 DWT 的 CPU 周期数，samples 统计完成的控制拍。 */
typedef struct
{
    /* 中断耗时与峰值、超预算次数、长间隔次数和控制拍数。 */
    uint32_t cycles, peak_cycles, overruns, late_intervals, samples;
    /* 配置或零偏变更序号，以及启动时采用的存储版本标记。 */
    uint32_t revision, loaded_at_boot;
    uint32_t peak_jitter, peak_outer_delay;
    /* 外环位置（°）、转速（rpm）、相电流（A）和未做外环滤波的电机轴角度（°）。 */
    float position, rpm, ia, ib, ic, motor_deg;
    uint8_t energized;
    /* 实测与目标电流（A）、轴电压（V）、模型前馈和扰动补偿电流（A）。 */
    float id, iq, iq_target, vd, vq, speed_ff_a, dob_a;
    uint32_t bad_frames, peak_write_cycles, half_period_misses;
    AxisVoltage volts;
    uint8_t fault, aligned, homed, locked, calibrating, storage_warning;
    /* status 描述当前帧，trip 保留触发停机的原因。 */
    EncoderStatus status, trip;
    /* 分段耗时峰值，用于定位中断内的主要开销。 */
    uint32_t peak_spi, peak_feedback, peak_drive, peak_calibration, peak_adc;
    uint32_t raw_count, unlocks, cal_stage, peak_interval, missing_adc;
    int64_t position_counts;
    float mechanical_rad, electrical_rad, park_rad, inverse_rad, corrected_count;
    float velocity_rad_s, electrical_rad_s, joint_rad, user_rad, innovation_rad;
    /* 双向扫角的峰值误差、均方根误差、重复性误差（rad）和估算极对数。 */
    float cal_peak, cal_rms, cal_repeat, inferred_poles;
    EncoderStatus cal_reason;
} AxisMonitor;

/* 被动录波只采集数据，不生成激励，也不改写运动指令。 */
#define AXIS_TRACE_N 1024u

/* 单行录波的默认布局。外拖测角和三环录波复用这块内存，字段含义见 trace_sample。 */
typedef struct
{
    float ia, ib, ic, vd, vq, bus;
    uint32_t phase_count, cycles;
} AxisTraceRow;

/* 录波控制。request 选择模式，stride 为抽取间隔（拍），count 为已写行数，status 为进度。 */
typedef struct
{
    uint32_t request, stride, count, status;
} AxisTrace;

extern volatile AxisTrace axis_trace;
extern volatile AxisTraceRow axis_records[AXIS_TRACE_N];
/* 原始采样、滤波结果与标定状态，调试时先看 busy、result、zero_valid。 */
extern volatile AxisSenseMonitor axis_sense;
void axis_adc_frame(const uint16_t raw[4]);
extern volatile AxisMailbox axis_mailbox;
extern volatile AxisMonitor axis_monitor;
/* 本地调试或总线状态机写入运动指令，axis_remote 标明当前是否由主站接管。 */
extern volatile AxisCommand axis_command;
extern volatile uint8_t axis_remote;
/* 仅控制三相的六路输出，CH4 独立触发 ADC，停机采样仍需保留。 */
#define AXIS_PHASES                                                                                    \
    (TIM_CCER_CC1E | TIM_CCER_CC1NE | TIM_CCER_CC2E | TIM_CCER_CC2NE | TIM_CCER_CC3E | TIM_CCER_CC3NE)
extern volatile uint32_t axis_irq_start;
void axis_board_init(void);
void axis_board_sample(void);
void axis_service(void);
AxisResult axis_parameter(AxisOperation op, uint16_t id, float *value);
extern volatile uint8_t axis_esc_fault;
/* 本地标定和确认操作要求调用方显式传入该值，避免普通参数写入误触发。 */
#define AXIS_FIXTURE_KEY 6701u
int axis_pwm_allowed(void);
void axis_watchdog_1ms(void);
void axis_irq_timing(uint32_t start);

#endif
