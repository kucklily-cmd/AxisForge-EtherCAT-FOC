/**
 * @file axis_protection.h
 * @brief 电气、热负荷和运行时限保护。
 */
#ifndef AXIS_PROTECTION_H
#define AXIS_PROTECTION_H
#include "axis_temperature.h"
#include "axis_link.h"

/* 位号越小优先级越高。物理保护、编码器和总线共享事件记录，分别确认根因。 */
enum AxisCause
{
    PF_DRIVER,
    PF_PWM,
    PF_CURRENT,
    PF_DQ,
    PF_HIGH,
    PF_LOW,
    PF_SAMPLE,
    PF_OFFSET,
    PF_SUM,
    PF_BUS,
    PF_DEADLINE,
    PF_HEALTH,
    PF_SPI,
    PF_ENCODER,
    PF_SPEED,
    PF_REFERENCE,
    PF_FOLLOW,
    PF_TORQUE,
    PF_MOTOR,
    PF_BOARD,
    PF_MOTOR_NTC,
    PF_BOARD_NTC,
    PF_CONFIG,
    PF_WATCHDOG,
    PF_NETWORK,
    PF_SYNC,
    PF_COMMAND,
    PF_CANCEL,
    PF_SUSTAINED,
    PF_STALL,
    PF_LOAD,
    PF_COUNT
};

#define PF_BIT(i) (1u << (i))

enum
{
    PROTECT_OK,
    PROTECT_WARNING,
    PROTECT_LIMIT,
    PROTECT_STOP,
    PROTECT_QUICK,
    PROTECT_OFF
};

/* 心跳检查位图，分别代表采样、闭环、主循环、温度、通信及实时预算异常。 */
enum
{
    WD_ADC = 1,
    WD_FOC = 2,
    WD_MAIN = 4,
    WD_TEMP = 8,
    WD_ECAT = 16,
    WD_BUDGET = 32
};

/* 故障发生时的现场快照，stamp 为毫秒时刻，tick 为控制拍号，pwm 保存关断前状态。 */
typedef struct
{
    uint32_t stamp, tick, causes, status, mode, al, cycles, pwm;
    float ia, ib, ic, id, iq, target, volts, motor_c, board_c, load, rpm, position;
} AxisIncident;

/* 故障汇总。active 表示当前原因，latched 保留未确认位，origin 与 latest 分别保留首次和最近现场。 */
typedef struct
{
    uint32_t latched, active, warnings, total, first, highest, action, head;
    uint32_t count[PF_COUNT];
    AxisIncident latest, origin;
} AxisFault;

/* 热负荷与动态限流状态。heat 为归一化热负荷，thermal 为温度允许比例，fraction 为最终可用比例。 */
typedef struct
{
    float heat, fraction, thermal, allowed_a, allowed_iq, allowed_nm, equivalent_a;
    /* 过峰值与堵转时长、三相电流和超限拍数、允许复位前的稳定时长。 */
    uint32_t peak_ms, stall_ms, balanced, stable_ms;
    uint8_t hot_load;
} AxisProtection;

/* 每毫秒汇总的负载输入。mean_square 为电流矢量幅值的平方均值（A²）。 */
typedef struct
{
    float mean_square, rpm, request_rpm, error_deg;
    uint8_t mode, powered, moving_position;
} AxisLoad;

/* 各执行路径的进度计数，TIM6 根据相邻读数判断是否停滞。 */
typedef struct
{
    uint32_t adc, current, main, temperature, ethercat;
} AxisHeartbeats;

/* prior 保存上次心跳，age 保存各路径的停滞时间（ms），unhealthy 为异常位图。 */
typedef struct
{
    AxisHeartbeats prior, age;
    uint32_t unhealthy, late, feeds, reset_flags, peak_fast, peak_ms, peak_temperature;
} AxisHealth;

uint16_t axis_fault_code(uint32_t bits);
uint32_t axis_fault_bit(uint16_t code);
unsigned axis_fault_action(uint32_t bits);
int axis_fault_capture(AxisFault *fault, uint32_t bits, const AxisIncident *event);
void axis_fault_clear(AxisFault *fault, uint32_t bits);
uint32_t axis_electrical(AxisProtection *state, const AxisProtectionParams *p,
                         const volatile AxisSenseMonitor *sample, uint32_t prior);
uint32_t axis_load_step(AxisProtection *state, const AxisConfig *cfg, AxisLoad input,
                        float temperature_limit);
uint32_t axis_watch_check(AxisHealth *s, AxisHeartbeats beats, unsigned timeout, int current_required,
                          int network_required, int overrun);
#endif
